package org.firstinspires.ftc.teamcode.auto.red;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.auto.AutonomousSample;
import org.firstinspires.ftc.teamcode.components.ComponentShell;
import org.firstinspires.ftc.teamcode.components.FlowerIntake;

@Configurable
@Autonomous(name = "RedGardenEgo")
public class RedGardenEgo extends AutonomousSample {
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
        MoveCurve(p.of(7.5, 16, Math.toRadians(270)), p.of(34, 27, 0), 1, 2, true);
        MoveLinear(p.of(7.5, 6.75, Math.toRadians(270)), 0.5, 1, true);
        WaitForBalls(4, 0.5);

        MoveCurve2C(p.of(60.9, 134, Math.toRadians(270)), p.of(40, 60, 0), p.of(15.6, 91, 0), 1, 6, true);
        Pause(0.5);
        Shoot();

        SetFlower(FlowerIntake.FlowerState.FLOWER);
        MoveCurve2C(p.of(22, 47, Math.toRadians(180)), p.of(5, 120, 0), p.of(55.7, 43.8, 0), 1, 6, true);
        MoveLinear(p.of(11, 47, Math.toRadians(180)), 1, 2, true);
        WaitForBalls(4, 0.5);

        MoveLinear(p.of(22, 47, Math.toRadians(180)), 0.5, 1, true);
        MoveCurve2C(p.of(60.9, 134, Math.toRadians(270)), p.of(10, 60, 0), p.of(20, 80, 0), 1, 6, true);
        Pause(0.5);
        Shoot();

        SetFlower(FlowerIntake.FlowerState.FLOWER);
        Pause(0.1);
        MoveCurve(p.of(46.4, 124.3, Math.toRadians(90)), p.of(64, 114, 0), 1, 1, true);
        MoveLinear(p.of(47, 130.5, Math.toRadians(90)), 0.5, 1, true);
        WaitForBalls(4, 0.5);
        MoveLinear(p.of(47, 123, Math.toRadians(90)), 1, 1, true);
        MoveLinear(p.of(47, 130.5, Math.toRadians(90)), 1, 1, true);
        Pause(0.5);
        Shoot();

        MoveCurve(p.of(13, 115, Math.toRadians(0)), p.of(64, 114, 0), 1, 2, true);
        SetFlower(FlowerIntake.FlowerState.UP);
        End();
    }
}
