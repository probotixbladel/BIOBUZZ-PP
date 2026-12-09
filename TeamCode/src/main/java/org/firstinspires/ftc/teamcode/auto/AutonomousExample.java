package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;

import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.components.ComponentShell;
@Disabled
@Configurable
@Autonomous(name = "AutonomousExample")
public class AutonomousExample extends AutonomousSample {
    @Override
    public void init() {
        // to start you need to define the startpose and alliance and the run the init from the autonomous sample
        startPose = p.of(8, 8, Math.toRadians(90));
        alliance = ComponentShell.Alliance.RED;
        super.init();

        //here you see different functions to call

        MoveCurve(p.of(24, 72, Math.toRadians(0)), p.of(48, 24, Math.toRadians(0)), 1, 10, true);
        Pause(10);
        MoveLinear(p.of(48, 24, Math.toRadians(0)), 1, 2, true);
        End();
    }
}
