package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

public class Prism {
    private HardwareMap hwm;
    private ServoImplEx prism;
    private ComponentShell comps;
    private double hue = 0;
    public Prism (HardwareMap hwm, ComponentShell cmps) {
        this.hwm = hwm;
        prism = hwm.get(ServoImplEx.class, "prism");
        prism.setPwmRange(new PwmControl.PwmRange(500, 2500));
        this.comps = cmps;
    }

    public void update() {
        switch (comps.detector.ballNum) {
            case 0:
                hue = 0; // OFF
                break;
            case 1:
                hue = 13; // RED
                break;
            case 2:
                hue = 30; // ORANGE
                break;
            case 3:
                hue = 280; // BLUE
                break;
            case 4:
                hue = 145; // GREEN
                break;
        }
        prism.setPosition(hueToPosition(hue));
    }

    // hue: 0-360 degrees (0 = red, 120 = green, 240 = blue)
    private double hueToPosition(double hue) {
        double micros = 1070 + (hue / 360.0) * 860;   // 1070-1930µs, away from the edges
        return (micros - 500.0) / 2000.0;
    }
}
