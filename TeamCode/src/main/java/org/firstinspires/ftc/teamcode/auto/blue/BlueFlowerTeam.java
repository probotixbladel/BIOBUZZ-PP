package org.firstinspires.ftc.teamcode.auto.blue;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.red.RedFlowerTeam;

@Configurable
@Autonomous(name = "BlueFlowerTeam")
public class BlueFlowerTeam extends RedFlowerTeam {
    @Override
    public void init(){
        mirror = true;
        super.init();
    }
}
