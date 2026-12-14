package org.firstinspires.ftc.teamcode.auto.red;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutonomousSample;
import org.firstinspires.ftc.teamcode.components.ComponentShell;

@Configurable
@Autonomous(name = "ParkRed")
public class ParkRed extends AutonomousSample {
    @Override
    public void init() {
        // to start you need to define the startpose and alliance and the run the init from the autonomous sample
        startPose = p.of(7, 36, Math.toRadians(0));
        alliance = ComponentShell.Alliance.RED;
        super.init();

        Pause(8);
        MoveLinear(p.of(7, 15, 0), 1, 1, true);
        MoveCurve(p.of(15, 120, 0), p.of(37, 36, 0), 1, 5, true);
        End();
    }
}