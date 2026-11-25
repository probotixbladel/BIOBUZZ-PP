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
    private double prevVTarget = 0;
    public Shooter(HardwareMap hwm, ComponentShell comps){
        this.hardwareMap = hwm;
        this.shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        this.shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        this.shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        this.comps = comps;
        pid = Controller.pid(kp, 0, kd).plus(Controller.proportionalFeedforward(kf));
    }

    public void update() {
        if(kp != Constants.Shooter.P || kd != Constants.Shooter.D || kf != Constants.Shooter.F) {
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
            }
            else {
                hivePos = Constants.Field.HIVE_POS_RED_UP;
            }
        }
        else {
            if (comps.alliance == ComponentShell.Alliance.BLUE) {
                hivePos = Constants.Field.HIVE_POS_BLUE_DOWN;
            }
            else {
                hivePos = Constants.Field.HIVE_POS_RED_DOWN;
            }
        }

        double deltaX = Math.sqrt((comps.follower.pose().x() - hivePos.x()) * (comps.follower.pose().x() - hivePos.x())
                                + (comps.follower.pose().y() - hivePos.y()) * (comps.follower.pose().y() - hivePos.y())) * 0.0254;

        double alpha = Math.toRadians(Constants.Shooter.SHOOTER_ANGLE);
        double v = prevV;
        /*
        * LUCKY YOU IM GONNA EXPLAIN MY MATH:
        * -0.5 * G * T^2 + V * SIN(A) * T + DELTA_Y = 0
        * T = (DELTA_X) / (V * COS(A))
        * (-G * DELTA_X^2) / (2 * V^2 * COS^2(A)) + (V * SIN(A) * DELTA_X) / (V * COS(A)) + DELTA_Y = 0
        * -G * DELTA_X^2 = (TAN(A) * DELTA_X - DELTA_Y) * 2 * V^2 * COS^2(A)
        * SOOOOOO
        * V = SQRT((-G * DELTA_X^2) / (2 * COS^2(A)(TAN(A) * DELTA_X - DELTA_Y)))
         */
        if ((2 * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE))
                * (Math.tan(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * deltaX - Constants.Field.DELTA_HEIGHT) > 0)) {
            v = Math.sqrt((-Constants.Field.GRAV_ACC * deltaX * deltaX) / (2 * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE))
                    * (Math.tan(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * deltaX - Constants.Field.DELTA_HEIGHT))) * Constants.Shooter.AIR_RES_COMP_MULT;

            /*
            double targetAngle = Math.atan2(hivePos.y() - comps.follower.pose().y(), hivePos.x() - comps.follower.pose().x());
            double targetVX = Math.cos(alpha) * targetV;
            double targetVY = Math.sin(alpha) * targetV;
            double targetVXX = Math.cos(targetAngle) * targetVX;
            double targetVXY = Math.sin(targetAngle) * targetVX;

            double vXX = targetVXX - comps.follower.velocity().vx * 0.0254;
            double vXY = targetVXY - comps.follower.velocity().vy * 0.0254;

            v = Math.sqrt(vXX * vXX + vXY * vXY + targetVY * targetVY) + overrideOffset;*/
            prevV = v;
        }
        double deltaTime = deltaX / (v * Math.cos(alpha));
        Pose targetPos = new Pose(hivePos.x() - comps.follower.velocity().vx * deltaTime, hivePos.y() - comps.follower.velocity().vy * deltaTime);
        // WE THEN SHIFT THE TARGETPOS WITH THE CALCULATED TIME SO WE CAN CALC IT AGAIN BUT WITH SOTM

        double deltaXNew = Math.sqrt((comps.follower.pose().x() - targetPos.x()) * (comps.follower.pose().x() - targetPos.x())
                + (comps.follower.pose().y() - targetPos.y()) * (comps.follower.pose().y() - targetPos.y())) * 0.0254;

        double targetV = prevVTarget;
        // SOTM SHIII
        if ((2 * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE))
                * (Math.tan(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * deltaXNew - Constants.Field.DELTA_HEIGHT) > 0)) {
            targetV = Math.sqrt((-Constants.Field.GRAV_ACC * deltaXNew * deltaXNew) / (2 * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * Math.cos(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE))
                    * (Math.tan(Math.toRadians(Constants.Shooter.SHOOTER_ANGLE)) * deltaXNew - Constants.Field.DELTA_HEIGHT))) * Constants.Shooter.AIR_RES_COMP_MULT;
            prevV = targetV;
        }


        double shooterVel = pid.calculate(toTicksPerSec(targetV), toTicksPerSec(targetV) - shooter.getVelocity());
        comps.telemetryM.addData("targetV: ", toTicksPerSec(targetV));
        comps.telemetryM.addData("Shooter calc: ", shooterVel);
        shooter.setVelocity(shooterVel);
        comps.telemetryM.addData("currentV: ", shooter.getVelocity());

    }

    private double toTicksPerSec(double v) {               // m/s
        double wheelRevPerSec =  v / (2 * Math.PI * Constants.Shooter.FLYWHEEL_RADIUS); // radius in m -> rev/s
        double motorRevPerSec = wheelRevPerSec * Constants.Shooter.GEAR;                  // motor rev/s
        return motorRevPerSec * Constants.Shooter.TICKS_PER_REV;                          // ticks/s
    }

}
