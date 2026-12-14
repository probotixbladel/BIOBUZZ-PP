package org.firstinspires.ftc.teamcode.auto.blue;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.red.ParkRed;

@Configurable
@Autonomous(name = "ParkBlue")
public class ParkBlue extends ParkRed {
    @Override
    public void init() {
        mirror = true;
        super.init();
    }
}
