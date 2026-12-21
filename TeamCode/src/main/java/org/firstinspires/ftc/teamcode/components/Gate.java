package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Const;
import org.firstinspires.ftc.teamcode.util.Constants;

import java.util.Timer;

public class Gate {
    public Servo gate;
    private ComponentShell comps;
    public ElapsedTime Timer = new ElapsedTime();
    public gateState state = gateState.CLOSED;
    public boolean override = false;
    public enum gateState {
        OPENED,
        CLOSED
    }
    public Gate(HardwareMap hwm, ComponentShell cmps) {
        this.comps = cmps;
        this.gate = hwm.get(Servo.class, "gate");
        Timer.reset();
    }

    public void openGate() {
        if(comps.shooter.posState == Shooter.PosState.INZONE && comps.turret.state == Turret.TurretState.READY) {
            state = gateState.OPENED;
        }
    }

    public void closeGate() {
        state = gateState.CLOSED;
    }

    public void update() {
        if (!override) {
            switch (state) {
                case OPENED:
                    if (comps.shooter.state == Shooter.ShooterState.READY) {
                        if (gate.getPosition() != Constants.Gate.OPEN_POS) {
                            gate.setPosition(Constants.Gate.OPEN_POS);
                        }
                    }
                    if (Timer.seconds() > Constants.Gate.MAX_SHOOT_TIME || comps.detector.ballNum < 1
                            || comps.shooter.posState == Shooter.PosState.MISS
                            || comps.turret.state == Turret.TurretState.DEADZONE) {
                        closeGate();
                    }
                    break;
                case CLOSED:
                    if (gate.getPosition() != Constants.Gate.CLOSE_POS) {
                        gate.setPosition(Constants.Gate.CLOSE_POS);
                    }
                    Timer.reset();
                    break;
            }

        }
    }
}
