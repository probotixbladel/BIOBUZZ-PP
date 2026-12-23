package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class Constants {
    @Configurable
    public static class Intake {
        public static double INTAKE_POWER = 1;
        public static double STATIC_POWER = 0;
        public static double OUTTAKE_POWER = -1;
        public static double SHOOT_INTAKE_POWER = 1;
    }

    @Configurable
    public static class Throughput {
        public static double INTHROUGH_POWER = 0.8;
        public static double STATIC_POWER = 0;
        public static double OUTTHROUGH_POWER = -0.8;
        public static double SHOOTTHROUGH_POWER = 1;

    }

    @Configurable
    public static class Limelight {
        public static double HEIGHT = 8.976378; // In inches the height from the floor to the lens
        public static double FORWARD_OFFSET = 7.677165; // In inches the offset of the limelight, forward is positive, backward is negative
        public static double LATERAL_OFFSET = 1.574803; // In inches the offset of the limelight, right is positive, left is negative
        public static double ANGLE = 65; // In degrees the angle between the vertical and the direction of the lens
    }

    @Configurable
    public static class Gate {
        public static double CLOSE_POS = 0.35;
        public static double OPEN_POS = 0.6;
        public static double MAX_SHOOT_TIME = 2;
    }

    @Configurable
    public static class Shooter {
        public static double MIDLE_SPEED = 1230;
        public static double MIDLE_SPACE = 35;
        public static final double TICKS_PER_REV = 28;
        public static double SHOOTER_ANGLE = 73;
        public static double RES_COMP_MULT = 4.55;
        public static double SOTM_MULT = 4.4; // Random ahh multiplier this piece of shit needs smh
        public static double FLYWHEEL_RADIUS = 0.1;
        public static double P = 250;
        public static double D = 0;
        public static double F = 10;
        public static double GEAR = (double) 36 / 30;
        public static double OVERRIDE_CHANGE = 50;
        public static double MAX_VEL = 2000;
    }

    @Configurable
    public static class Turret {
        public static double ENC_DIR_LEFT = -1;
        public static double ENC_DIR_RIGHT = -1;
        public static double MIN_ANGLE = 160;          // robot-relative (0 = facing front) [0-360]
        public static double RANGE = 380;
        public static double ZERO_OFFSET = 180; // this shi is measured
        public static double ZERO_OFFSET_RIGHT = -0.232;
        public static double ZERO_OFFSET_LEFT = -0.108;

        public static final double RATIO_RIGHT = 12.0 / 15.0; // enc/turret
        public static final double RATIO_LEFT = 10.0 / 12.0;
        public static double P_POS = 0.003;
        public static double D_POS = 0.0002;
        public static double KS = 0.03;
        public static double KV = 0.0004;
        public static double KA = 0.000015;
        public static double READY_RANGE = 15; // how far the turret can be from its target to be "ready"
        public static double OVERRIDE_CHANGE = 1;
        public static boolean TUNING = false;
        public static double TUNE_VEL = 5;
        public static double TUNE_ACC = 0;

    }

    @Configurable
    public static class Field {
        public static Pose BLUE_STARTPOSE = new Pose(132, 83.6, Math.toRadians(180));
        public static Pose RED_STARTPOSE = new Pose(5, 64, Math.toRadians(0));
        public static double GRAV_ACC = -9.81;
        public static double DELTA_HEIGHT = 1.2;
        public static Pose HIVE_POS_RED_DOWN = new Pose(62, 65);
        public static Pose HIVE_POS_RED_UP = new Pose(55, 80);
        public static Pose HIVE_POS_BLUE_DOWN = new Pose(80, 60);
        public static Pose HIVE_POS_BLUE_UP = new Pose(85, 78);
    }

    @Configurable
    public static class Flower {
        public static double LEFT_UP = 0.85;
        public static double LEFT_BLOCK = 0.3;
        public static double LEFT_FLOWER = 0.07;

    }

    @Configurable
    public static class Prism {
        public static double COLOUR_0 = 13; // RED
        public static double COLOUR_1 = 13; // RED
        public static double COLOUR_2 = 30; // ORANGE
        public static double COLOUR_3 = 280; // BLUE
        public static double COLOUR_4 = 145; // GREEN
        public static double BLINKTIME = 0.2;
    }

    @Configurable
    public static class GlobalShutter {
        public static double FOV = 70;
        public static double H = 800;
        public static double W = 1280;
        public static double H_CAM = 27.5;
        public static double ALPHA = 20;
        public static double FORWARD_OFFSET = 5.5;
        public static double LATERAL_OFFSET = 9.8;
        public static Pose BLUE_AUDIENCE_TAG = new Pose(84, 60);
        public static Pose BLUE_SCORING_TAG = new Pose(84, 82);
        public static Pose RED_AUDIENCE_TAG = new Pose(58, 60);
        public static Pose RED_SCORING_TAG = new Pose(58, 82);
    }

    @Configurable
    public static class General {
        public static boolean LOGGING = false;
        public static boolean TELEMETRY = false;
    }
}
