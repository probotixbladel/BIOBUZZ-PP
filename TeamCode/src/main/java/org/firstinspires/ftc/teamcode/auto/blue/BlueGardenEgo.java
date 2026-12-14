package org.firstinspires.ftc.teamcode.auto.blue;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.red.RedGardenEgo;

@Configurable
@Autonomous(name = "BlueGardenEgo")
public class BlueGardenEgo extends RedGardenEgo {
    @Override
    public void init() {
        mirror = true;
        super.init();
    }
}
