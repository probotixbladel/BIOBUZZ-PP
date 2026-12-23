package org.firstinspires.ftc.teamcode.components;

import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.follower.Follower;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.DataLogger;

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
    public FloodGate floodgate;
    public Prism prism;
    public DataLogger dataLogger;
    public GlobalShutter globalShutter;
    public boolean showcase;

    public enum Alliance {
        BLUE,
        RED
    }

    public ComponentShell (HardwareMap hwm, Follower flw, TelemetryManager tm, Alliance al, PoseFactory pf, boolean single, boolean show) {
        this.showcase = show;
        this.alliance = al;
        this.poseFac = pf;
        this.hardwareMap = hwm;
        this.follower = flw;
        this.telemetryM = tm;
        this.singlePlayer = single;
        //this.limelight = new Limelight(hwm, tm, flw, pf);

        if (Constants.General.LOGGING) {
            dataLogger = new DataLogger("robot_log.txt");
        }


        this.intake = new Intake(hwm, this);
        this.through = new Throughput(hwm, this);
        this.gate = new Gate(hwm, this);
        this.detector = new Detector(hwm, this);
        this.turret = new Turret(hwm, this);
        this.shooter = new Shooter(hwm, this);
        this.flowerIntake = new FlowerIntake(hwm);
        this.floodgate = new FloodGate(hardwareMap);
        this.prism = new Prism(hardwareMap, this);
        this.globalShutter = new GlobalShutter(hardwareMap, this);
    }

    @SuppressLint("SuspiciousIndentation")
    public void update() {

        //limelight.update();
        if (Constants.General.TELEMETRY) {
            telemetryM.addData("detecting: ", detector.ballNum);
            telemetryM.addData("Pos= ", follower.pose());
            telemetryM.addData("al: ", alliance);
            telemetryM.addData("Vx", follower.velocity().vx);
            telemetryM.addData("SHOOTER: ", shooter.state);
            telemetryM.addData("GATE: ", gate.state);
            telemetryM.addData("TURRET: ", turret.state);
            telemetryM.addData("INZONE: ", shooter.posState);
            telemetryM.addData("FloodgateCurrent", floodgate.floodGateCurrent);
        }

        intake.update();
        through.update();
        detector.update();
        turret.update();
        shooter.update();
        flowerIntake.update();
        gate.update();
        floodgate.update();
        prism.update();
        globalShutter.update();
    }

    public void updateTeleop(Gamepad gamepad1, Gamepad gamepad2) {
        this.update();
        if(!singlePlayer) {
            if (gamepad2.left_bumper) {
                intake.state = Intake.intakeState.TAKE_OUT;
                through.state = Throughput.throughState.OUT_THROUGH;
            } else if (gamepad2.left_trigger > 0.2) {
                intake.state = Intake.intakeState.TAKE_IN;
                through.state = Throughput.throughState.IN_THROUGH;
            } else {
                intake.state = Intake.intakeState.TAKE_STATIC;
                through.state = Throughput.throughState.STATIC_THROUGH;
            }

            if (gamepad2.rightTriggerWasPressed()) {
                gate.openGate();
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


            // OVERRIDES: //

            // DPAD LEFT/RIGHT OVERRIDE TURRET
            if(gamepad2.dpadLeftWasPressed()) {
                turret.overrideOffset += Constants.Turret.OVERRIDE_CHANGE;
            }
            else if(gamepad2.dpadRightWasPressed()) {
                turret.overrideOffset -= Constants.Turret.OVERRIDE_CHANGE;
            }

            // DPAD UP/DOWN OVERRIDE SHOOTER
            if (gamepad2.dpadUpWasPressed()) {
                shooter.overrideOffset += Constants.Shooter.OVERRIDE_CHANGE;
            }
            else if(gamepad2.dpadDownWasPressed()) {
                shooter.overrideOffset -= Constants.Shooter.OVERRIDE_CHANGE;
            }

            // BACK STOP/START TURRET
            if (gamepad2.backWasPressed()) {
                turret.enableTurret = !turret.enableTurret;
            }

            // START RESET POSITION (IN CORNER NEXT TO HUMANPLAYER)
            if (gamepad2.startWasPressed()) {
                if (alliance == Alliance.BLUE) {
                    follower.setPose(Constants.Field.BLUE_STARTPOSE);
                }
                else {
                    follower.setPose(Constants.Field.RED_STARTPOSE);
                }
            }

            // X OVERRIDE GATE
            if (gamepad2.x) {
                gate.override = true;
                gate.gate.setPosition(Constants.Gate.OPEN_POS);
            }
            else {
                gate.override = false;
            }

            // RIGHT BUMPER OVERRIDE THROUGHPUT
            if (gamepad2.right_bumper) {
                through.override = true;
                through.through.setPower(Constants.Throughput.INTHROUGH_POWER);
            }
            else {
                through.override = false;
            }
        }
        else {
            if (gamepad1.left_bumper) {
                intake.state = Intake.intakeState.TAKE_OUT;
                through.state = Throughput.throughState.OUT_THROUGH;
            } else if (gamepad1.left_trigger > 0.2) {
                intake.state = Intake.intakeState.TAKE_IN;
                through.state = Throughput.throughState.IN_THROUGH;
            } else {
                intake.state = Intake.intakeState.TAKE_STATIC;
                through.state = Throughput.throughState.STATIC_THROUGH;
            }

            if (gamepad1.rightTriggerWasPressed()) {
                gate.openGate();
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

            // OVERRIDES: //

            // DPAD LEFT/RIGHT OVERRIDE TURRET
            if(gamepad1.dpadLeftWasPressed()) {
                turret.overrideOffset += Constants.Turret.OVERRIDE_CHANGE;
            }
            else if(gamepad1.dpadRightWasPressed()) {
                turret.overrideOffset -= Constants.Turret.OVERRIDE_CHANGE;
            }

            // DPAD UP/DOWN OVERRIDE SHOOTER
            if (gamepad1.dpadUpWasPressed()) {
                shooter.overrideOffset += Constants.Shooter.OVERRIDE_CHANGE;
            }
            else if(gamepad1.dpadDownWasPressed()) {
                shooter.overrideOffset -= Constants.Shooter.OVERRIDE_CHANGE;
            }

            // BACK STOP/START TURRET
            if (gamepad1.backWasPressed()) {
                turret.enableTurret = !turret.enableTurret;
            }

            // START RESET POSITION (IN CORNER NEXT TO HUMANPLAYER)
            if (gamepad1.startWasPressed()) {
                if (alliance == Alliance.BLUE) {
                    follower.setPose(Constants.Field.BLUE_STARTPOSE);
                }
                else {
                    follower.setPose(Constants.Field.RED_STARTPOSE);
                }
            }

            // X OVERRIDE GATE
            if (gamepad1.x) {
                gate.override = true;
                gate.gate.setPosition(Constants.Gate.OPEN_POS);
            }
            else {
                gate.override = false;
            }

            // RIGHT BUMPER OVERRIDE THROUGHPUT
            if (gamepad1.right_bumper) {
                through.override = true;
                through.through.setPower(Constants.Throughput.INTHROUGH_POWER);
            }
            else {
                through.override = false;
            }
        }

        if (Constants.General.LOGGING) {
            dataLogger.put("pose", follower.pose());
            dataLogger.write();
        }

    }

    public void stop() {
        if (Constants.General.LOGGING) {
            dataLogger.close();
        }
    }
}
