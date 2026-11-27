package org.firstinspires.ftc.teamcode.components;

import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.follower.Follower;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.util.Constants;

@Configurable
public class ComponentShell {
    private PoseFactory poseFac;
    public boolean singlePlayer;
    public Follower follower;
    public TelemetryManager telemetryM;
    public Alliance alliance;
    public HardwareMap hardwareMap;
    public Intake intake;
    public Throughput through;
    public Gate gate;
    public Detector detector;
    public Shooter shooter;
    public Turret turret;
    public FlowerIntake flowerIntake;
    public Limelight limelight;
    public enum Alliance {
        BLUE,
        RED
    }

    public ComponentShell (HardwareMap hwm, Follower flw, TelemetryManager tm, Alliance al, PoseFactory pf, boolean single) {
        this.alliance = al;
        this.poseFac = pf;
        this.hardwareMap = hwm;
        this.follower = flw;
        this.telemetryM = tm;
        this.singlePlayer = single;
        //this.limelight = new Limelight(hwm, tm, flw, pf);
        this.intake = new Intake(hwm);
        this.through = new Throughput(hwm);
        this.gate = new Gate(hwm);
        this.detector = new Detector(hwm);
        this.turret = new Turret(hwm, this);
        this.shooter = new Shooter(hwm, this);
        this.flowerIntake = new FlowerIntake(hwm);
    }

    @SuppressLint("SuspiciousIndentation")
    public void update() {

        //limelight.update();
        telemetryM.addData("detecting: ", detector.findBallNum());
        telemetryM.addData("Pos= ", follower.pose());
        telemetryM.addData("al: ", alliance);
        telemetryM.addData("Vx", follower.velocity().vx);

        intake.update();
        through.update();
        detector.update();
        turret.update();
        shooter.update();
        flowerIntake.update();
    }

    public void updateTeleop(Gamepad gamepad1, Gamepad gamepad2) {
        this.update();
        if(!singlePlayer) {
            if (gamepad2.left_bumper) {
                intake.state = Intake.intakeState.TAKE_OUT;
                through.state = Throughput.throughState.OUT_THROUGH;
            } else if (gamepad2.left_trigger > 0.2) {
                intake.state = Intake.intakeState.TAKE_IN;
                if (detector.findBallNum() < 2) {
                    through.state = Throughput.throughState.IN_THROUGH;
                }
                else {
                    through.state = Throughput.throughState.STATIC_THROUGH;
                }
            } else {
                intake.state = Intake.intakeState.TAKE_STATIC;
                through.state = Throughput.throughState.STATIC_THROUGH;
            }

            if (gamepad2.right_trigger > 0.2) {
                gate.openGate();
            } else {
                gate.closeGate();
            }


            if (gamepad2.bWasPressed()) {
                flowerIntake.state = FlowerIntake.FlowerState.BLOCK;
            }
            else if (gamepad2.aWasPressed()) {
                flowerIntake.state = FlowerIntake.FlowerState.FLOWER;
            }

            /*/ OVERRIDES:
            if(gamepad2.dpadLeftWasPressed()) {
                turret.overrideOffset -= Constants.Turret.OVERRIDE_CHANGE;
            }
            else if(gamepad2.dpadRightWasPressed()) {
                turret.overrideOffset += Constants.Turret.OVERRIDE_CHANGE;
            }
            if (gamepad2.dpadUpWasPressed()) {
                shooter.overrideOffset += Constants.Turret.OVERRIDE_CHANGE;
            }
            else if(gamepad2.dpadDownWasPressed()) {
                shooter.overrideOffset -= Constants.Turret.OVERRIDE_CHANGE;
            }*/
        }
        else {
            if (gamepad1.left_bumper) {
                intake.state = Intake.intakeState.TAKE_OUT;
                through.state = Throughput.throughState.OUT_THROUGH;
            /*if (detector.findBallNum() < 2) {
            }
            else {
                through.state = Throughput.throughState.STATIC_THROUGH;
            }*/
            } else if (gamepad1.left_trigger > 0.2) {
                intake.state = Intake.intakeState.TAKE_IN;
                through.state = Throughput.throughState.IN_THROUGH;
            /*if (detector.findBallNum() < 2) {
            }
            else {
                through.state = Throughput.throughState.STATIC_THROUGH;
            }*/
            } else {
                intake.state = Intake.intakeState.TAKE_STATIC;
                through.state = Throughput.throughState.STATIC_THROUGH;
            }

            if (gamepad1.right_trigger > 0.2) {
                gate.openGate();
            } else {
                gate.closeGate();
            }


            if (gamepad1.bWasPressed()) {
                flowerIntake.state = FlowerIntake.FlowerState.BLOCK;
            }
            else if (gamepad1.aWasPressed()) {
                flowerIntake.state = FlowerIntake.FlowerState.FLOWER;
            }
            else if (gamepad1.yWasPressed()) {
                flowerIntake.state = FlowerIntake.FlowerState.UP;
            }
        }
    }
}
