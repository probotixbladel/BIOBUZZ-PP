package org.firstinspires.ftc.teamcode.auto.red;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutonomousSample;
import org.firstinspires.ftc.teamcode.components.ComponentShell;
import org.firstinspires.ftc.teamcode.components.FlowerIntake;



@Configurable
@Autonomous(name = "RedFlowerTeam")
public class RedFlowerTeam extends AutonomousSample {
    @Override
    public void init() {
        // to start you need to define the startpose and alliance and the run the init from the autonomous sample
        startPose = p.of(58, 134.5, Math.toRadians(270)); //deze shit schiet de verkeerde kant op
        alliance = ComponentShell.Alliance.RED;
        super.init();

        Pause(10); //wachten op alliance
        Shoot();

        SetFlower(FlowerIntake.FlowerState.FLOWER);
        MoveCurve(p.of(52, 124.3, Math.toRadians(90)), p.of(50, 100, 0), 1, 1, true); //flower
        MoveLinear(p.of(52, 130.5, Math.toRadians(90)), 0.5, 1, true);
        WaitForBalls(4, 0.5);

        MoveLinear(p.of(52, 123, Math.toRadians(90)), 1, 1, true); //shoot
        MoveLinear(p.of(52, 130.5, Math.toRadians(90)), 1, 1, true);
        Pause(0.5);
        Shoot();

        MoveCurve(p.of(13, 115, Math.toRadians(0)), p.of(64, 114, 0), 1, 2, true);
        SetFlower(FlowerIntake.FlowerState.UP);

        End();

    }
}