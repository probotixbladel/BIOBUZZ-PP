package org.firstinspires.ftc.teamcode.components;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.AnalogInput;
@Configurable
public class FloodGate {
    private final AnalogInput floodGateSens;
    public double floodGateCurrent = 0;
    public FloodGate(HardwareMap hwm) {
        floodGateSens = hwm.get(AnalogInput.class, "FloodGateEnc");

    }
    public void update() {
        floodGateCurrent = floodGateSens.getVoltage() / 3.3 * 80; //80A Max Current
    }
}