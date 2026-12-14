package org.firstinspires.ftc.teamcode.auto.blue;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.red.RedGardenTeam;

@Configurable
@Autonomous(name = "BlueGardenTeam")
public class BlueGardenTeam extends RedGardenTeam {
    @Override
    public void init(){
        mirror = true;
        super.init();
    }
}
