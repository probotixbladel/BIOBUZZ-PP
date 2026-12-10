package org.firstinspires.ftc.teamcode.auto.red;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutonomousSample;
import org.firstinspires.ftc.teamcode.components.ComponentShell;

@Configurable
@Autonomous(name = "RedGardenTeam")
public class RedGardenTeam extends AutonomousSample {
    @Override
    public void init() {
        // to start you need to define the startpose and alliance and the run the init from the autonomous sample
        startPose = p.of(55, 6.75, Math.toRadians(90));
        alliance = ComponentShell.Alliance.RED;
        super.init();

        Pause(2);
        Shoot();

        MoveCurve(p.of(7.5, 16, Math.toRadians(270)), p.of(51.1, 31.2, 0), 1, 2, true);
        MoveLinear(p.of(7.5, 6.1, Math.toRadians(270)), 0.5, 1, true);
        MoveLinear(p.of(7.5, 16, Math.toRadians(270)), 1, 1, true);
        MoveLinear(p.of(7.5, 6.1, Math.toRadians(270)), 0.5, 1, true);
    }
}
