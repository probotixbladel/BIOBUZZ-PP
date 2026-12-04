package org.firstinspires.ftc.teamcode.drive;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.components.ComponentShell;
import org.firstinspires.ftc.teamcode.components.Storage;
import org.firstinspires.ftc.teamcode.util.Constants;

@Configurable
@TeleOp(name="Red Reset", group="Linear OpMode")
public class RedReset extends LinearOpMode {

    @Override
    public void runOpMode() {
        Storage.write(ComponentShell.Alliance.RED, Constants.Field.RED_STARTPOSE);
    }
}
