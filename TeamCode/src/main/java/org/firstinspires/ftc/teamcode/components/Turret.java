package org.firstinspires.ftc.teamcode.components;

import com.pedropathing.controllers.Controller;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.util.Constants;

import java.util.Arrays;
public class Turret {
    public CRServo turretRight;
    public CRServo turretLeft;
    private ElapsedTime loopTime = new ElapsedTime();
    private VoltageSensor battery;
    private final AnalogInput anIn_Right;
    private final AnalogInput anIn_Left;
    private final ComponentShell comps;
    private double rightOffset = 0;
    private double leftOffset = 0;
    private Controller pid;
    private double kp;
    private double kd;
    private double lastTarget = 0;
    private double lastV = 0;
    private double lastTurretAngle = 0;
    private double lastTurretV = 0;
    private double tuningV = Constants.Turret.TUNE_VEL;
    private double tuningDir = 1;
    private double tuningTarget = 0;
    public TurretState state = TurretState.READY;
    public boolean enableTurret = true;
    public double overrideOffset = 0;
    public enum TurretState {
        READY,
        DEADZONE
    }


    public Turret(HardwareMap hwm, ComponentShell comps) {
        this.turretRight = hwm.get(CRServo.class, "turretRight");
        this.turretLeft = hwm.get(CRServo.class, "turretLeft");
        this.anIn_Right = hwm.get(AnalogInput.class, "anInRight");
        this.anIn_Left = hwm.get(AnalogInput.class, "anInLeft");
        this.battery = hwm.voltageSensor.iterator().next();

        turretLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        turretRight.setDirection(DcMotorSimple.Direction.FORWARD);
        this.comps = comps;

        rightOffset = wrap360(Constants.Turret.ENC_DIR_RIGHT * anIn_Right.getVoltage() / anIn_Right.getMaxVoltage() * 360.0);
        leftOffset  = wrap360(Constants.Turret.ENC_DIR_LEFT * anIn_Left.getVoltage() / anIn_Left.getMaxVoltage() * 360.0);
        pid = Controller.pid(kp, 0, kd);
    }

    public void update() {
        double dt = loopTime.seconds();
        loopTime.reset();
        if (enableTurret) {
            if (kp != Constants.Turret.P_POS || kd != Constants.Turret.D_POS) {
                kp = Constants.Turret.P_POS;
                kd = Constants.Turret.D_POS;
                pid = Controller.pid(kp, 0, kd);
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

            // WE NORMALIZE ALL ANGLES SO ITS LOCAL TO THE ROBOTS ROTATION AND START AT MINANGLE SO IT CANT MATHEMATICALLY TURN FROM MIN TO MAX AND VICE VERSA
            double currentAngle = getAngle(anIn_Right, anIn_Left) - Constants.Turret.MIN_ANGLE;
            double targetAngle = wrap360(wrap360(Math.toDegrees(Math.atan2(hivePos.y() - pose.y(), hivePos.x() - pose.x())) - Math.toDegrees(pose.heading())) - Constants.Turret.MIN_ANGLE + overrideOffset);
            if (targetAngle + 360 < Constants.Turret.RANGE && Math.abs(targetAngle + 360 - currentAngle) < Math.abs(targetAngle - currentAngle)) {
                targetAngle += 360;
            }
            double maxNorm = Constants.Turret.RANGE;

            double turretV = (currentAngle - lastTurretAngle) / dt;
            double turretA = (turretV - lastTurretV) / dt;

            comps.telemetryM.addData("TurretV: ", turretV);
            comps.telemetryM.addData("TurretA: ", turretA);
            comps.telemetryM.addData("turretAngle: ", currentAngle);
            comps.telemetryM.addData("targeRel: ", targetAngle);

            double target = 0;
            if (!Constants.Turret.TUNING) {
                target = Math.min(targetAngle, maxNorm);
            }
            else {
                if (currentAngle < 45) {
                    tuningDir = 1;
                    tuningV = Constants.Turret.TUNE_VEL;
                }
                else if (currentAngle > 45 + 180) {
                    tuningDir = -1;
                    tuningV = Constants.Turret.TUNE_VEL;
                }
                tuningTarget += tuningV * dt * tuningDir;
                tuningV += Constants.Turret.TUNE_ACC * dt;
                target = tuningTarget;
            }

            //double maxRatio = Math.max(Constants.Turret.RATIO_RIGHT, Constants.Turret.RATIO_LEFT);
            //double rightScale = Constants.Turret.RATIO_RIGHT / maxRatio;   // 1.0
            //double leftScale = Constants.Turret.RATIO_LEFT / maxRatio;    // 0.96

            double error = target - currentAngle;
            double v = (target - lastTarget) / dt;
            double a = (v - lastV) / dt;

            double calc = pid.calculate(target, error) + Constants.Turret.KS * Math.signum(error) + Constants.Turret.KV * v + Constants.Turret.KA * a;
            turretRight.setPower((calc / battery.getVoltage()) * 12);// * rightScale);
            turretLeft.setPower((calc / battery.getVoltage()) * 12);// * leftScale);

            lastTarget = target;
            lastV = v;
            lastTurretAngle = currentAngle;
            lastTurretV = turretV;

            state = TurretState.READY;

            if (Constants.General.LOGGING) {
                comps.dataLogger.put("turret angle", currentAngle);
                comps.dataLogger.put("target angle", targetAngle);
                comps.dataLogger.put("turret power", calc);
            }
        }
        else {
            state = TurretState.READY;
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

    public double getHeading() {
        return Math.toRadians(wrap360(getAngle(anIn_Right, anIn_Left) + Math.toDegrees(comps.follower.pose().heading())));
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