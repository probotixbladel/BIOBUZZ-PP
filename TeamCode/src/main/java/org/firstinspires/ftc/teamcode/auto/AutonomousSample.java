package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.utils.Timer;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.components.ComponentShell;
import org.firstinspires.ftc.teamcode.components.FlowerIntake;
import org.firstinspires.ftc.teamcode.components.Gate;
import org.firstinspires.ftc.teamcode.components.Intake;
import org.firstinspires.ftc.teamcode.components.Storage;
import org.firstinspires.ftc.teamcode.components.Throughput;
import org.firstinspires.ftc.teamcode.util.Constants;

@Configurable
@Disabled
@Autonomous(name = "AutonomousSample")
public class AutonomousSample extends OpMode {
    /*
    This is AutonomousSample, the idea is that every autonomous inherits this class
    to call functions in the order the robot should perform them
    so we can make autonomouses easily.
    */

    public PoseFactory p = PoseFactory.radians();
    private Follower follower;
    List<LynxModule> allHubs;
    public ElapsedTime Timer = new ElapsedTime();
    private Timer pathTimer, actionTimer, opmodeTimer;
    public Pose startPose;
    public ComponentShell comps;
    private TelemetryManager telemetryM;
    public ComponentShell.Alliance alliance;
    private boolean stop = false;
    private Pose lastPose;
    private int currentStepPlayed = 0;
    private List<List<Object>> steps = new ArrayList<>();
    public boolean mirror = false;
    public enum Actions {
        MOVE,
        FOLLOWPATH,
        PAUSE,
        SHOOT,
        WAITTOFINISHSHOT,
        FLOWER,
        WAITFORBALLS,
        END
    }

    private List<Object> newStep(Object... values) {
        List<Object> step = new ArrayList<>(Arrays.asList(values));
        steps.add(step);
        return step;
    }
    public void MoveLinear(Pose to, double speed, double time, boolean waitTilFinished) {
        Path path;
        if (!mirror) {
            path = Paths.line(lastPose, to).linear(lastPose, to).with(
                    org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed));
            lastPose = to;
        }
        else {
            path = Paths.line(lastPose, Mirror(to)).linear(lastPose, Mirror(to)).with(
                    org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed));
            lastPose = Mirror(to);
        }
        newStep(Actions.MOVE, path);
        newStep(Actions.FOLLOWPATH, time, waitTilFinished);
    }

    public void MoveCurve(Pose to, Pose control, double speed, double time, boolean waitTilFinished) {
        Path path;
        if (!mirror) {
            path = Paths.curve(lastPose, control, to).linear(lastPose, to).with(
                    org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed));
            lastPose = to;
        }
        else {
            path = Paths.curve(lastPose, Mirror(control), Mirror(to)).linear(lastPose, Mirror(to)).with(
                    org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed));
            lastPose = Mirror(to);
        }
        newStep(Actions.MOVE, path);
        newStep(Actions.FOLLOWPATH, time, waitTilFinished);
    }

    public void MoveCurve2C(Pose to, Pose control1, Pose control2, double speed, double time, boolean waitTilFinished) {
        Path path;
        if (!mirror) {
            path = Paths.curve(lastPose, control1, control2, to).linear(lastPose, to).with(
                    org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed));
            lastPose = to;
        }
        else {
            path = Paths.curve(lastPose, Mirror(control1), Mirror(control2), Mirror(to)).linear(lastPose, Mirror(to)).with(
                    org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed));
            lastPose = Mirror(to);
        }
        newStep(Actions.MOVE, path);
        newStep(Actions.FOLLOWPATH, time, waitTilFinished);
    }

    public void SetFlower(FlowerIntake.FlowerState state) {
        newStep(Actions.FLOWER, state);
    }
    public void Shoot() {

        newStep(Actions.SHOOT);
        newStep(Actions.WAITTOFINISHSHOT);
    }

    public void Pause(double time) {
        newStep(Actions.PAUSE, time);
    }
    public void WaitForBalls(int balls, double time) {

        newStep(Actions.WAITFORBALLS, balls, time);
    }

    public void End() {
        newStep(Actions.END);
    }


    public void autonomousPathUpdate() {
        comps.intake.state = Intake.intakeState.TAKE_IN;
        comps.through.state = Throughput.throughState.IN_THROUGH;
        List<Object> step = steps.get(currentStepPlayed);
        switch((Actions) step.get(0)) {
            case FLOWER:
                comps.flowerIntake.state = (FlowerIntake.FlowerState) step.get(1);
                pathTimer.reset();
                currentStepPlayed++;
                break;
            case SHOOT:
                comps.gate.openGate();
                currentStepPlayed++;
                break;

            case WAITTOFINISHSHOT:
                if (comps.gate.state == Gate.gateState.CLOSED) {
                    pathTimer.reset();
                    currentStepPlayed++;
                }
                break;

            case PAUSE:
                if (pathTimer.seconds() > (double) step.get(1)) {
                    pathTimer.reset();
                    currentStepPlayed++;
                }
                break;

            case WAITFORBALLS:
                if (pathTimer.seconds() > (double) step.get(2) || comps.detector.ballNum >= (int) step.get(1)) {
                    pathTimer.reset();
                    currentStepPlayed++;
                }
                break;

            case MOVE:
                follower.follow((Path) step.get(1));
                pathTimer.reset();
                currentStepPlayed++;
                break;

            case FOLLOWPATH:
                if((boolean) step.get(2)) {  // step 1 is the max time and step 2 is the waitTilFinished bool
                    if(!follower.isBusy() || pathTimer.seconds() > (double) step.get(1)) {
                        pathTimer.reset();
                        currentStepPlayed++;
                    }
                }
                else{
                    if(pathTimer.seconds() > (double) step.get(1)){
                        pathTimer.reset();
                        currentStepPlayed++;
                    }
                }
                break;

            case END:
                stop = true;
                break;

        }
    }

    private Pose Mirror(Pose pos) {
        return p.of(144 - pos.x(), 144 - pos.y(), Math.PI - pos.heading());
    }

    @Override
    public void init() {
        stop = false;
        currentStepPlayed = 0;
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        pathTimer = new Timer();
        actionTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.reset();
        pathTimer.reset();

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.createFollower(hardwareMap);
        if (!mirror) {
            follower.setPose(startPose);
        }
        else {
            follower.setPose(Mirror(startPose));
        }
        lastPose = startPose;
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        if (mirror) {
            if (alliance == ComponentShell.Alliance.BLUE) {
                alliance = ComponentShell.Alliance.RED;
            }
            else {
                alliance = ComponentShell.Alliance.BLUE;
            }
        }
            comps = new ComponentShell(hardwareMap, follower, telemetryM, alliance, p, true, false);
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        follower.update();
        if(!stop) {
            autonomousPathUpdate();
        }

        comps.update();

        telemetryM.debug("x", follower.pose().x());
        telemetryM.debug("y", follower.pose().y());
        telemetryM.debug("heading", follower.pose().heading());
        telemetryM.debug("Timer: ", Timer.seconds());
        telemetryM.debug("isBusy: ", follower.isBusy());
        telemetryM.update();
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
        opmodeTimer.reset();
        pathTimer.reset();
    }

    @Override
    public void stop() {
        Storage.write(alliance, follower.pose());
    }
}
