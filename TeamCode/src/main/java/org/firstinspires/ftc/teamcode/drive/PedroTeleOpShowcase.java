package org.firstinspires.ftc.teamcode.drive;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Configurable
@TeleOp(name="PedroTeleop Showcase", group="Linear OpMode")
public class PedroTeleOpShowcase extends PedroTeleOp {
    @Override
    public void init() {
        showcase = true;
        singlePlayer = true;
        super.init();
    }
}