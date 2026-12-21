package org.firstinspires.ftc.teamcode.components;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.Constants;

public class Prism {
    private HardwareMap hwm;
    private ServoImplEx prism;
    private ComponentShell comps;
    private double hue = 0;
    private ElapsedTime blinkTimer = new ElapsedTime();
    private boolean blinkOn = false;
    public Prism (HardwareMap hwm, ComponentShell comps) {
        this.hwm = hwm;
        prism = hwm.get(ServoImplEx.class, "prism");
        prism.setPwmRange(new PwmControl.PwmRange(500, 2500));
        this.comps = comps;
        blinkTimer.reset();
    }

    public void update() {
        switch (comps.detector.ballNum) {
            case 0:
                if (blinkTimer.seconds() > Constants.Prism.BLINKTIME) { // SO THE ZERO BLINKS
                    blinkOn = !blinkOn;
                    blinkTimer.reset();
                }
                if (blinkOn) {
                    hue = Constants.Prism.COLOUR_0;
                }
                else {
                    hue = 0;
                }
                break;
            case 1:
                hue = Constants.Prism.COLOUR_1;
                break;
            case 2:
                hue = Constants.Prism.COLOUR_2;
                break;
            case 3:
                hue = Constants.Prism.COLOUR_3;
                break;
            case 4:
                hue = Constants.Prism.COLOUR_4;
                break;
        }
        if (prism.getPosition() != hueToPosition(hue)) {
            prism.setPosition(hueToPosition(hue));
        }
    }

    // hue: 0-360 degrees (0 = red, 120 = green, 240 = blue)
    private double hueToPosition(double hue) {
        double micros = 1070 + (hue / 360.0) * 860;   // 1070-1930µs, away from the edges
        return (micros - 500.0) / 2000.0;
    }
}
