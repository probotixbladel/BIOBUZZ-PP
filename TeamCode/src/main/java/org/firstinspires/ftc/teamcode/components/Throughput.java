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
public class Throughput {
    private HardwareMap hardwareMap;
    public DcMotorEx through;
    private ComponentShell comps;
    public throughState state = throughState.STATIC_THROUGH;
    public boolean override = false;
    public enum throughState{
        STATIC_THROUGH,
        IN_THROUGH,
        OUT_THROUGH,
    }

    public Throughput(HardwareMap hwm, ComponentShell cmps) {
        this.hardwareMap = hwm;
        this.comps = cmps;
        this.through = hardwareMap.get(DcMotorEx.class, "through");
        this.through.setDirection(DcMotorSimple.Direction.FORWARD);
        this.through.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void update() {
        if (!override) {
            switch (state) {
                case STATIC_THROUGH:
                    if (comps.gate.state == Gate.gateState.CLOSED) {
                        setPowerBufferd(Constants.Throughput.STATIC_POWER);
                    } else {
                        setPowerBufferd(Constants.Throughput.SHOOTTHROUGH_POWER);
                    }
                    break;

                case IN_THROUGH:
                    if (!comps.detector.topBalls() ) {
                        setPowerBufferd(Constants.Throughput.INTHROUGH_POWER);
                    } else if (comps.gate.state == Gate.gateState.OPENED) {
                        setPowerBufferd(Constants.Throughput.SHOOTTHROUGH_POWER);
                    } else {
                        setPowerBufferd(Constants.Throughput.STATIC_POWER);
                    }
                    break;

                case OUT_THROUGH:
                    setPowerBufferd(Constants.Throughput.OUTTHROUGH_POWER);
                    break;
            }
        }
    }

    public void setPowerBufferd(double newPower) {
        if (through.getPower() != newPower) {
            through.setPower(newPower);
        }
    }
}
