package org.firstinspires.ftc.teamcode.components;

import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.follower.Follower;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.util.Constants;

@Configurable
public class Intake {
    private HardwareMap hardwareMap;
    public DcMotorEx intake;
    private ComponentShell comps;
    public intakeState state = intakeState.TAKE_STATIC;
    public double lastPower = 0;
    public enum intakeState {
        TAKE_IN,
        TAKE_OUT,
        TAKE_STATIC
    }

    public Intake(HardwareMap hwm, ComponentShell cmps) {
        this.hardwareMap = hwm;
        this.comps = cmps;
        this.intake = hardwareMap.get(DcMotorEx.class, "intake");
        this.intake.setDirection(DcMotorSimple.Direction.FORWARD);
        this.intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void update() {
        switch (state){
            case TAKE_IN:
                if (comps.detector.ballNum < 5) {
                    if (comps.gate.state == Gate.gateState.CLOSED) {
                        setPowerBufferd(Constants.Intake.INTAKE_POWER);
                    } else {
                        setPowerBufferd(Constants.Intake.SHOOT_INTAKE_POWER);
                    }
                }
                else {
                    setPowerBufferd(Constants.Intake.OUTTAKE_POWER);
                }
                break;

            case TAKE_OUT:
                setPowerBufferd(Constants.Intake.OUTTAKE_POWER);
                break;

            case TAKE_STATIC:
                if(comps.gate.state == Gate.gateState.CLOSED) {
                    if (comps.detector.ballNum < 5) {
                        setPowerBufferd(Constants.Intake.STATIC_POWER);
                    }
                    else {
                        setPowerBufferd(Constants.Intake.OUTTAKE_POWER);
                    }
                }
                else {
                    setPowerBufferd(Constants.Intake.SHOOT_INTAKE_POWER);
                }
                break;
        }
    }

    public void setPowerBufferd(double newPower) {
        if (lastPower != newPower) {
            intake.setPower(newPower);
            lastPower = newPower;
        }
    }
}
