package org.firstinspires.ftc.teamcode.drive;
import static org.firstinspires.ftc.teamcode.pedro.Constants.createFollower;

import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import android.annotation.SuppressLint;

import org.firstinspires.ftc.teamcode.components.ComponentShell;
import org.firstinspires.ftc.teamcode.components.Storage;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.DriveByWire;

import java.util.List;

@Configurable
@TeleOp(name="Puppit")
public class Puppit extends OpMode {
    private PoseFactory poseFac = PoseFactory.radians();
    private Follower follower;
    private ComponentShell Comps;
    private TelemetryManager telemetryM;
    private double kp;
    private double kd;
    private double kf;

    // VARIABLES TO TUNE:
    public static double INTAKE_POWER;
    public static double THROUGH_POWER;
    public static double GATE_POS;
    public static double SHOOTER_SPEED = 0;
    public static double TURRET_A_SPEED = 0;
    public static double TURRET_B_SPEED = 0;
    public static double FLOWER_POS_LEFT = 0;


    @SuppressLint("SuspiciousIndentation")
    @Override
    public void init() {
        follower = createFollower(hardwareMap);
        follower.update();
        follower.update();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        Comps = new ComponentShell(hardwareMap, follower, telemetryM, ComponentShell.Alliance.BLUE, poseFac, false, false);

        INTAKE_POWER = Constants.Intake.STATIC_POWER;
        THROUGH_POWER = Constants.Throughput.STATIC_POWER;
        GATE_POS = Constants.Gate.CLOSE_POS;

    }


    @SuppressLint("SuspiciousIndentation")
    @Override
    public void loop() {
        //Comps.update();
        Comps.intake.intake.setPower(INTAKE_POWER);
        Comps.through.through.setPower(THROUGH_POWER);
        Comps.gate.gate.setPosition(GATE_POS);
        Comps.shooter.shooter.setVelocity(SHOOTER_SPEED);
        Comps.turret.turretLeft.setPower(TURRET_A_SPEED);
        Comps.turret.turretRight.setPower(TURRET_B_SPEED);
        Comps.flowerIntake.flowerLeft.setPosition(FLOWER_POS_LEFT);
        Comps.flowerIntake.flowerRight.setPosition(1 - FLOWER_POS_LEFT);




        telemetryM.addData("Intake: ", INTAKE_POWER);
        telemetryM.addData("Through: ", THROUGH_POWER);
        telemetryM.addData("Gate: ", GATE_POS);
        telemetryM.addData("Vx", Comps.follower.velocity().vx);
        telemetryM.addData("Shooter: ", SHOOTER_SPEED);
        telemetryM.addData("Shooter speed: ", Comps.shooter.shooter.getVelocity());
        /*telemetryM.addData("Turret a, b: ", new double[]{TURRET_A_SPEED, TURRET_B_SPEED});
        telemetryM.addData("detecting: ", Comps.detector.findBallNum());
        telemetryM.addData("Pos= ", follower.pose());
        telemetryM.addData("al: ", Comps.alliance);
        telemetryM.addData("Turret angle: ", Comps.turret.angle());
        telemetryM.addData("Turret targetangle: ", Comps.turret.targetAngle());
        telemetryM.addData("Turret velCmd: ", Comps.turret.velCmd());
        telemetryM.addData("Turretvel Left", Comps.turret.servoVelLeft());
        telemetryM.addData("Turretvel Right", Comps.turret.servoVelRight());*/
        telemetryM.update();
    }
}
