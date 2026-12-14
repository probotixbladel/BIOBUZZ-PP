package org.firstinspires.ftc.teamcode.components;

import com.pedropathing.controllers.Controller;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Constants;

public class Shooter {
    private HardwareMap hardwareMap;
    public DcMotorEx shooter;
    private ComponentShell comps;
    private Controller pid;
    private double kp;
    private double kd;
    private double kf;
    public double overrideOffset = 0;
    private double prevV = 0;
    private Pose vVector = new Pose(0, 0);
    private double targetVZ = 0;
    public PosState posState = PosState.INZONE;
    public ShooterState state = ShooterState.LOW;
    public enum ShooterState {
        HIGH,
        LOW,
        READY
    }
    public enum PosState {
        INZONE,
        MISS
    }
    public Shooter(HardwareMap hwm, ComponentShell comps){
        this.hardwareMap = hwm;
        this.shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        this.shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        this.shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        this.comps = comps;
        pid = Controller.pid(kp, 0, kd).plus(Controller.proportionalFeedforward(kf));
    }

    public void update() {
        if (!comps.showcase) {
            if (kp != Constants.Shooter.P || kd != Constants.Shooter.D || kf != Constants.Shooter.F) {
                kp = Constants.Shooter.P;
                kd = Constants.Shooter.D;
                kf = Constants.Shooter.F;
                pid = Controller.pid(kp, 0, kd).plus(Controller.proportionalFeedforward(kf));
            }
            Pose pose = comps.follower.pose();
            Pose hivePos = new Pose(0, 0);
            if (pose.y() > 72) {
                if (comps.alliance == ComponentShell.Alliance.BLUE) {
                    hivePos = Constants.Field.HIVE_POS_BLUE_UP;
                } else {
                    hivePos = Constants.Field.HIVE_POS_RED_UP;
                }
            } else {
                if (comps.alliance == ComponentShell.Alliance.BLUE) {
                    hivePos = Constants.Field.HIVE_POS_BLUE_DOWN;
                } else {
                    hivePos = Constants.Field.HIVE_POS_RED_DOWN;
                }
            }

            vVector = calcTargetVelocity(hivePos);
            double v = Math.sqrt(vVector.x() * vVector.x() + vVector.y() * vVector.y() + targetVZ * targetVZ);

            double shooterVel = pid.calculate(toTicksPerSec(v) + overrideOffset, toTicksPerSec(v) + overrideOffset - shooter.getVelocity());
            comps.telemetryM.addData("targetV: ", toTicksPerSec(v) + overrideOffset);
            comps.telemetryM.addData("Shooter calc: ", shooterVel);
            shooter.setVelocity(shooterVel);
            comps.telemetryM.addData("currentV: ", shooter.getVelocity());
            if (shooter.getVelocity() < toTicksPerSec(v) + overrideOffset - 200) {
                state = ShooterState.LOW;
            } else if (shooter.getVelocity() > toTicksPerSec(v) + overrideOffset + 200) {
                state = ShooterState.HIGH;
            } else {
                state = ShooterState.READY;
            }
        }
        else {
            shooter.setVelocity(500);
            state = ShooterState.READY;
        }
    }

    private Pose calcTargetVelocity(Pose hivePos) {
        double alpha = Math.toRadians(Constants.Shooter.SHOOTER_ANGLE);
        double deltaX = Math.sqrt((comps.follower.pose().x() - hivePos.x()) * (comps.follower.pose().x() - hivePos.x())
                + (comps.follower.pose().y() - hivePos.y()) * (comps.follower.pose().y() - hivePos.y())) * 0.0254;

        Pose target1 = findNewPose(deltaX, hivePos);
        // WE THEN SHIFT THE TARGETPOS WITH THE CALCULATED TIME SO WE CAN CALC IT AGAIN BUT WITH SOTM
        double deltaX1 = Math.sqrt((comps.follower.pose().x() - target1.x()) * (comps.follower.pose().x() - target1.x())
                + (comps.follower.pose().y() - target1.y()) * (comps.follower.pose().y() - target1.y())) * 0.0254;
        Pose target2 = findNewPose(deltaX1, hivePos);
        double deltaX2 = Math.sqrt((comps.follower.pose().x() - target2.x()) * (comps.follower.pose().x() - target2.x())
                + (comps.follower.pose().y() - target2.y()) * (comps.follower.pose().y() - target2.y())) * 0.0254;
        Pose target3 = findNewPose(deltaX2, hivePos);
        double deltaX3 = Math.sqrt((comps.follower.pose().x() - target3.x()) * (comps.follower.pose().x() - target3.x())
                + (comps.follower.pose().y() - target3.y()) * (comps.follower.pose().y() - target3.y())) * 0.0254;

        double targetV = prevV;
        double heading = Math.atan2(target3.y() - comps.follower.pose().y(), target3.x() - comps.follower.pose().x());
        Pose vVector = new Pose(Math.cos(heading) * targetV, Math.sin(heading) * targetV);
        targetVZ = Math.sin(alpha) * targetV;

        // SOTM SHIII
        if ((2 * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE))
                * (Math.tan(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * deltaX3 - Constants.Field.DELTA_HEIGHT) > 0)) {
            targetV = Math.sqrt((-Constants.Field.GRAV_ACC * deltaX3 * deltaX3) / (2 * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE))
                    * (Math.tan(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * deltaX3 - Constants.Field.DELTA_HEIGHT))) * Constants.Shooter.RES_COMP_MULT;

            // SPLIT IT FOR CALC
            double targetVXY = Math.cos(alpha) * targetV;
            double targetVX = Math.cos(heading) * targetVXY;
            double targetVY = Math.sin(heading) * targetVXY;
            targetVZ = Math.sin(alpha) * targetV;

            vVector = new Pose(targetVX, targetVY);
            posState = PosState.INZONE;
            prevV = targetV;
        }
        else {
            posState = PosState.MISS;
        }
        return vVector;
    }

    private Pose findNewPose(double deltaX, Pose lastPos){
        double alpha = Math.toRadians(Constants.Shooter.SHOOTER_ANGLE);
        double v = prevV;

        if ((2 * Math.cos(alpha) * Math.cos(alpha)
                * (Math.tan(alpha) * deltaX - Constants.Field.DELTA_HEIGHT) > 0)) {
            v = Math.sqrt((-Constants.Field.GRAV_ACC * deltaX * deltaX) / (2 * Math.cos(alpha) * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE))
                    * (Math.tan(alpha) * deltaX - Constants.Field.DELTA_HEIGHT))) * Constants.Shooter.RES_COMP_MULT;
            prevV = v;
        }
        double deltaTime = deltaX / (v * Math.cos(alpha)) * Constants.Shooter.SOTM_MULT;
        return new Pose(lastPos.x() - comps.follower.velocity().vx * deltaTime, lastPos.y() - comps.follower.velocity().vy * deltaTime);
    }

    public Pose getVVector() {return vVector;}

    private double toTicksPerSec(double v) {               // m/s
        double wheelRevPerSec =  v / (2 * Math.PI * Constants.Shooter.FLYWHEEL_RADIUS); // radius in m -> rev/s
        double motorRevPerSec = wheelRevPerSec * Constants.Shooter.GEAR;                  // motor rev/s
        return motorRevPerSec * Constants.Shooter.TICKS_PER_REV;                          // ticks/s
    }

}
