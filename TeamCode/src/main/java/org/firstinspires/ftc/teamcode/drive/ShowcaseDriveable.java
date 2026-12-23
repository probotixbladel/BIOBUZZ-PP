package org.firstinspires.ftc.teamcode.drive;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@Configurable
@TeleOp(name="Driveable Showcase", group="Linear OpMode")
public class ShowcaseDriveable extends PedroTeleOp {
    @Override
    public void init() {
        driveableShowcase = true;
        showcase = true;
        singlePlayer = true;
        super.init();
    }
}