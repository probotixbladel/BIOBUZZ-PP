package org.firstinspires.ftc.teamcode.components;

import com.pedropathing.controllers.Controller;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Constants;

import java.util.Arrays;
public class Turret {
    public CRServo turretRight;
    public CRServo turretLeft;
    private final AnalogInput anIn_Right;
    private final AnalogInput anIn_Left;
    private final ComponentShell comps;
    private double rightOffset = 0;
    private double leftOffset = 0;
    private Controller pid;
    private double kp;
    private double kd;
    private double kf;
    public TurretState state = TurretState.READY;
    public boolean enableTurret = true;
    public double overrideOffset = 0;
    public enum TurretState {
        READY,
        DEADZONE
    }


    public Turret(HardwareMap hwm, ComponentShell comps) {
        // the strings are the device names in the Robot Configuration: left unchanged on purpose
        this.turretRight = hwm.get(CRServo.class, "turretRight");
        this.turretLeft = hwm.get(CRServo.class, "turretLeft");
        this.anIn_Right = hwm.get(AnalogInput.class, "anInRight");
        this.anIn_Left = hwm.get(AnalogInput.class, "anInLeft");

        turretLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        turretRight.setDirection(DcMotorSimple.Direction.REVERSE);
        this.comps = comps;

        //rightOffset = wrap360(Constants.Turret.ENC_DIR_RIGHT * anIn_Right.getVoltage() / anIn_Right.getMaxVoltage() * 360.0);
        //leftOffset  = wrap360(Constants.Turret.ENC_DIR_LEFT * anIn_Left.getVoltage() / anIn_Left.getMaxVoltage() * 360.0);
        pid = Controller.pid(kp, 0, kd).plus(Controller.proportionalFeedforward(kf));
    }

    public void update() {
        if (enableTurret) {
            if (kp != Constants.Turret.P || kd != Constants.Turret.D || kf != Constants.Turret.F) {
                kp = Constants.Turret.P;
                kd = Constants.Turret.D;
                kf = Constants.Turret.F;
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
            Pose vectorV = comps.shooter.getVVector();
            Pose targetPose = new Pose(comps.follower.pose().x() + vectorV.x(), comps.follower.pose().y() + vectorV.y());
            // WE NORMALIZE ALL ANGLES SO ITS LOCAL TO THE ROBOTS ROTATION AND START AT MINANGLE SO IT CANT MATHEMATICALLY TURN FROM MIN TO MAX AND VICE VERSA
            double currentAngle = getAngle(anIn_Right, anIn_Left) - Constants.Turret.MIN_ANGLE;
            double testTargetAngle = wrap360(wrap360(Math.toDegrees(Math.atan2(hivePos.y() - pose.y(), hivePos.x() - pose.x())) - Math.toDegrees(pose.heading())) - Constants.Turret.MIN_ANGLE);
            double targetAngle = wrap360(wrap360(Math.toDegrees(Math.atan2(targetPose.y() - pose.y(), targetPose.x() - pose.x())) - Math.toDegrees(pose.heading())) - Constants.Turret.MIN_ANGLE + overrideOffset);
            comps.telemetryM.addData("Difference new -oldangle", targetAngle - testTargetAngle);
            double maxNorm = wrap360(wrap360(Constants.Turret.RANGE + Constants.Turret.MIN_ANGLE) - Constants.Turret.MIN_ANGLE);
            double best = Double.NaN;
            for (double c = targetAngle; c <= Constants.Turret.RANGE; c += 360) {   // targetAngle, +360, +720, ...
                if (Double.isNaN(best) || Math.abs(c - currentAngle) < Math.abs(best - currentAngle)) best = c;
            }

            double target;
            if (Double.isNaN(best)) {   // only possible when RANGE < 360
                target = (targetAngle - Constants.Turret.RANGE < 360 - targetAngle) ? Constants.Turret.RANGE : 0;
                state = TurretState.DEADZONE;
            } else {
                target = best;
                state = Math.abs(best - currentAngle) > 180 ? TurretState.DEADZONE : TurretState.READY;
            }
            comps.telemetryM.addData("turretAngle: ", currentAngle);
            comps.telemetryM.addData("targeRel: ", targetAngle);
            comps.telemetryM.addData("target: ", target);

            double maxRatio = Math.max(Constants.Turret.RATIO_RIGHT, Constants.Turret.RATIO_LEFT);
            double rightScale = Constants.Turret.RATIO_RIGHT / maxRatio;   // 1.0
            double leftScale = Constants.Turret.RATIO_LEFT / maxRatio;    // 0.96
            double calc = -pid.calculate(target, target - currentAngle);
            turretRight.setPower(calc * rightScale);
            turretLeft.setPower(calc * leftScale);
        }
        else {
            state = TurretState.READY;
            turretRight.setPower(0);
            turretLeft.setPower(0);
        }
    }

    private double getAngle(AnalogInput rightIn, AnalogInput leftIn) {
        double right = wrapC(Constants.Turret.ENC_DIR_RIGHT * rightIn.getVoltage() / rightIn.getMaxVoltage() - Constants.Turret.ZERO_OFFSET_RIGHT);
        double left = wrapC(Constants.Turret.ENC_DIR_LEFT * leftIn.getVoltage() / leftIn.getMaxVoltage() - Constants.Turret.ZERO_OFFSET_LEFT);

        double denom = Constants.Turret.RATIO_RIGHT - Constants.Turret.RATIO_LEFT;
        double coarse = wrapC(right - left) / denom;

        double n = Math.round(coarse * Constants.Turret.RATIO_RIGHT - right);
        double turns = (n + right) / Constants.Turret.RATIO_RIGHT;
        return turns * 360 + 360; // Its zero is one turn less than it actually is
    }

    private double wrap01(double val) {
        return val - Math.floor(val);
    }

    private double wrapC(double val) {
        return val - Math.round(val);
    }
    private double wrap180(double angle) {
        double a = angle % 360;
        if (a > 180) return a - 360;
        if (a < -180) return a + 360;
        return a;
    }

    private double wrap360(double angle) {
        double a = wrap180(angle);
        if (a < 0) {
            return a + 360;
        }
        return a;
    }
}