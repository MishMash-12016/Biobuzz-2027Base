package org.firstinspires.ftc.teamcode.vision;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Subsystem.DriveTrain;

@Config
public final class LimelightTuning {
    // לשנות אם מתחילים באוטונומי / בעמדה אחרת (אחרי אוטונומי נשמר אוטומטית)
    public static boolean FIELD_CONFIGURED = true;
    public static double START_X_METERS = DriveTrain.pinpoint.getPosX(DistanceUnit.METER) ;
    public static double START_Y_METERS = DriveTrain.pinpoint.getPosY(DistanceUnit.METER) ;
    public static double START_HEADING_DEG = DriveTrain.pinpoint.getHeading(AngleUnit.DEGREES);

    public static int APRIL_TAG_PIPELINE = 0;
    public static boolean ENABLE_MEGATAG2 = true;
    public static double CORRECTION_WEIGHT = 0.50;
    public static double MAX_POSITION_ERROR_METERS = 0.30;
    public static double MAX_TURN_SPEED_DEG_PER_SEC = 180.0;

    public static double TURN_TOLERANCE_DEGREES = 2.0;
    // לכוונן על רובוט
    public static double TURN_KP = 0.015;
    // לכוונן על רובוט
    public static double TURN_KD = 0.0;
    // לכוונן (0-1)
    public static double MIN_TURN_POWER = 0.40;
    // לכוונן (0-1)
    public static double MAX_TURN_POWER = 0.80;

    public static double CAMERA_PITCH_DEGREES = 30.0;
    public static double LENS_HEIGHT_METERS = 0.31;

    public static double TARGET_HEIGHT_METERS = 1.2722;

    public static final String LIMELIGHT_HARDWARE_NAME = "limelight";
    public static final double CAMERA_FORWARD_METERS = -0.15;
    public static final double CAMERA_RIGHT_METERS = -0.05;
    // למדוד במעלות
    public static final double CAMERA_YAW_DEGREES = 180.0;
    // למדוד במעלות
    public static final double CAMERA_ROLL_DEGREES = 0.0;

    public enum Alliance {
        RED,
        BLUE
    }

    public enum HiveTarget {
        NONE,
        RED_AUDIENCE,
        RED_SCORING,
        BLUE_AUDIENCE,
        BLUE_SCORING
    }

    public static final class HivePosition {
        public double xMeters = 0.0;
        public double yMeters = 0.0;
        public boolean configured = false;

        public HivePosition(double xMeters, double yMeters, boolean configured) {
            this.xMeters = xMeters;
            this.yMeters = yMeters;
            this.configured = configured;
        }
    }

    public static Alliance ALLIANCE = Alliance.RED;
    public static HivePosition RED_AUDIENCE = new HivePosition(0.4154, -0.3237, true);
    public static HivePosition RED_SCORING = new HivePosition(-0.4154, -0.3237, true);
    public static HivePosition BLUE_AUDIENCE = new HivePosition(0.4154, 0.3241, true);
    public static HivePosition BLUE_SCORING = new HivePosition(-0.4154, 0.3241, true);

    public static HivePosition getHivePosition(HiveTarget target) {
        switch (target) {
            case RED_AUDIENCE:
                return RED_AUDIENCE;
            case RED_SCORING:
                return RED_SCORING;
            case BLUE_AUDIENCE:
                return BLUE_AUDIENCE;
            case BLUE_SCORING:
                return BLUE_SCORING;
            default:
                return null;
        }
    }
}
