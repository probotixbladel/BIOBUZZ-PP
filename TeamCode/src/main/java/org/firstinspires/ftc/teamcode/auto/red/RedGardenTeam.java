package org.firstinspires.ftc.teamcode.auto.red;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutonomousSample;
import org.firstinspires.ftc.teamcode.components.ComponentShell;
import org.firstinspires.ftc.teamcode.components.FlowerIntake;



@Configurable
@Autonomous(name = "RedGardenTeam")
public class RedGardenTeam extends AutonomousSample {
    @Override
    public void init() {
        // to start you need to define the startpose and alliance and the run the init from the autonomous sample
        startPose = p.of(55, 6.75, Math.toRadians(90));
        alliance = ComponentShell.Alliance.RED;
        super.init();

        comps.shooter.overrideOffset -= 50;
        Pause(2);
        Shoot();
        comps.shooter.overrideOffset = 0;

        SetFlower(FlowerIntake.FlowerState.FLOWER);
        MoveCurve(p.of(7.5, 16, Math.toRadians(270)), p.of(34, 27, 0), 1, 2, true); //garden
        MoveLinear(p.of(7.5, 6.75, Math.toRadians(270)), 0.5, 1, true);
        WaitForBalls(4, 0.5);


        MoveCurve(p.of(55, 10, Math.toRadians(90)), p.of(30, 30, 0), 1, 2, true); //shoot
        SetFlower(FlowerIntake.FlowerState.UP);
        Pause(12); //wachten op tip van de ander
        Shoot();

        SetFlower(FlowerIntake.FlowerState.FLOWER);
        MoveCurve(p.of(22, 47, Math.toRadians(180)), p.of(55, 35, 0), 1, 2, true); //flower
        MoveLinear(p.of(11, 47, Math.toRadians(180)), 0.5, 1, true);
        WaitForBalls(4, 0.5);

        MoveCurve(p.of(55, 10, Math.toRadians(90)), p.of(38, 50, 0), 1, 6, true); //shoot
        Pause(1);
        Shoot();

        MoveCurve(p.of(13, 110, Math.toRadians(0)), p.of(10, 32, 0), 1, 2, true); //park
        SetFlower(FlowerIntake.FlowerState.UP);

        End();



    }
}
