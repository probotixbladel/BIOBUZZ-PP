package org.firstinspires.ftc.teamcode.drive;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@Configurable
@TeleOp(name = "Prism PWM Test")
public class PrismPwmTest extends LinearOpMode {
    // position = (microseconds - 500) / 2000
    private double us(double micros) { return (micros - 500.0) / 2000.0; }
    public static double hue = 0;

    @Override
    public void runOpMode() {
        ServoImplEx prism = hardwareMap.get(ServoImplEx.class, "prism");
        prism.setPwmRange(new PwmControl.PwmRange(500, 2500));

        waitForStart();
        while (opModeIsActive()) {
            prism.setPosition(hueToPosition(hue));
        }
    }

    // hue: 0-360 degrees (0 = red, 120 = green, 240 = blue)
    private double hueToPosition(double hue) {
        double micros = 1070 + (hue / 360.0) * 860;   // 1070-1930µs, away from the edges
        return (micros - 500.0) / 2000.0;
    }
}
