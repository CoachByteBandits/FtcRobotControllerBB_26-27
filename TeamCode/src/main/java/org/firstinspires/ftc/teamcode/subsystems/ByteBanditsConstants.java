package org.firstinspires.ftc.teamcode.subsystems;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** Every tunable number and every robot-configuration name, in one place. */
public final class ByteBanditsConstants {

    private ByteBanditsConstants() { }   // constants only: never create one of these

    // HARDWARE CONSTANTS
    public static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    public static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    public static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    // TURRET SOFTWARE LIMITS & TUNING
    public static final double MIN_ANGLE_DEG = -175.0; //originally -90
    public static final double MAX_ANGLE_DEG =  175.0; //originally 90
    public static final double MANUAL_POWER  =  0.5; // Speed for X/A/B preset moves. originally 0.25
    public static final double AIM_TOLERANCE =  1.0;  // Deadband in degrees to prevent jitter
    public static final double KP_AIM        =  0.015; // Proportional gain for Limelight tracking (tune as needed)- The offset between Limelight and turret
    public static final double MIN_AIM_POWER =  0.06; // Minimum power to overcome turret friction
    public static final double MAX_AIM_POWER =  0.5; // Max auto-aim speed
    // Which way the turret turns for a positive tx. -1.0 is what the code always did.
    // Change to +1.0 ONLY if the turret rotates AWAY from the tag during auto-aim.
    public static final double AIM_SIGN      = 1.0; //originally -1.0
    // How close (degrees) the turret must be to a preset angle to count as "there".
    public static final double HOLD_TOLERANCE_DEG = 2.0;
    public static final DcMotorSimple.Direction SHOOTERFW_DIRECTION =  DcMotorSimple.Direction.FORWARD;

    // HOMING VARIABLES
    // Positive power must turn the turret toward positive degrees (to the right, seen from above).
    // The switch trips at the EDGE of the magnet, not its center, so the turret may be a degree
    // or two off straight-ahead when it trips. Measure that and put it in HOME_ANGLE_DEG.
    // Homing always FINISHES moving in the positive direction, so it always trips on the same edge.
    public static final double HOME_ANGLE_DEG  = 0.0; // turret angle at the moment the switch trips; 0 = straight ahead. Originally -2.0
    public static final double HOMING_POWER    = 0.25; // creep speed while searching (always positive here)
    public static final double SEARCH_DEG      = 175.0; // how far to look each way from the starting position. Originally 90
    public static final double HOMING_TIMEOUT  = 4.0;  // seconds before we give up (each phase). Originally 3.0
    public static final double HOMING_BACKOFF_DEG = 3.0; // most the turret backs off the magnet before the final approach. Originally 30.0
    public static final double TURRET_HOME_OFFSET_FROM_REAR_DEG = 3.5;
    public static final double TURRET_HOME_OFFSET_DIRECT_DEG = 7.0;

    // BANG-BANG HYSTERESIS
    // Full power turns ON when velocity < target - BANG_ENTER
    // Full power turns OFF (PIDF takes over) when velocity > target - BANG_EXIT
    public static final double BANG_ENTER = 150.0; // Originally 100.0
    public static final double BANG_EXIT = 80.0; // Originally 60.0

    // SHOOTER SPEED MODES
    public static final double[] SHOOTER_SPEEDS = {
            1170.0, 1180.0, 1200.0, 1220.0
    };

    // RGB tolerance: +/- 25 ticks/sec
    public static final double SHOOTER_RGB_TOLERANCE = 30.0;
    // The speed must stay inside the tolerance for this many loops in a row to count as "at target".
    // Stops the light (and the shoot button) flickering on a noisy reading. 1 = old behavior.
    public static final int SHOOTER_READY_LOOPS = 3;

    // FIELD (Pedro coordinates, inches)
    public static final double START_X = 9.0;
    public static final double START_Y = 120.0;
    public static final double START_HEADING_DEG = 90.0;

    // RED, audience side
    public static final double HIVE_AUDIENCE_X = 60;
    public static final double HIVE_AUDIENCE_Y = 58.5;

    // RED, far side
    public static final double HIVE_FAR_X = 59.34;
    public static final double HIVE_FAR_Y = 84.87;
    public static final double FIELD_MID_Y = 72.0;

    // ODOMETRY AIM
    public static final double ODO_AIM_POWER = 0.6;
    public static final double AIMED_TOLERANCE_DEG = 3.0;
    public static final double TURRET_TRIM_DEG = 0;

    // CAMERA AIM
    public static final double CAMERA_BORESIGHT_OFFSET_DEG = 0.0; // tx seen when turret is perfectly on target; calibrate on field
    public static final double AIM_FUSE_KP = 0.02;   // turret power per degree of fused error
    public static final double SHOOT_AIM_TOLERANCE_DEG = 1.5;
    public static final int SHOOT_AIM_READY_LOOPS = 5;

    // CAMERA DISTANCE
    public static final double CAMERA_HEIGHT = 16.25;
    public static final double TAG_HEIGHT = 49.0;
    public static final double DELTA_HEIGHT = TAG_HEIGHT - CAMERA_HEIGHT;
    public static final double CAMERA_PITCH_DEG = 30.0;

    // 90 DEGREE TURNS
    public static final double TURN_KP = 0.012;
    public static final double TURN_MIN_POWER = 0.12;
    public static final double TURN_MAX_POWER = 0.5;
    public static final double TURN_TOLERANCE_DEG = 2.0;
    public static final double TURN_TIMEOUT_SEC = 2.0;

    // EXTRA DIRECTION AND CONFIG NAMES
    public static final DcMotorSimple.Direction BOOSTER_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // SHOOTER SPECIFICATIONS
    public static final double TICKS_PER_REV = 537.7;  // 5203 312 RPM (19.2:1 Gear Ratio)
    public static final double MAX_RPM = 312.0;
    public static final double SHOOTER_SPEED_LIMIT = 0.50;
    public static final double MAX_TICKS_PER_SEC = ((MAX_RPM * TICKS_PER_REV) / 60.0) * SHOOTER_SPEED_LIMIT;
    public static final double Y_BUTTON_POWER = 0.60;
    public static final double TRIGGER_MODE_MAX_POWER = 1.0;
    public static final double TRIGGER_DEADBAND = 0.05;

    // RGB SETTINGS
    // Find the real numbers for your light with "RgbIndicator UT" (color finder mode).
    public static final double CYAN = 0.56;
    public static final double GREEN = 0.50;
    public static final double RED = 0.277;
    public static final double BLUE = 0.615;
    public static final double RGB_OFF = 0;

    // LED Strip Settings
    public static final double LED_STRIP_1 = 1.0;
    public static final double LED_STRIP_0 = 0.0;
    // SHOOTER GATE
    public static final double GATE_OUT = 0.35;
    public static final double GATE_IN = 0.0;

    // KICKER SETTINGS
    public static final double KICKER_OUT = 0.35;
    public static final double KICKER_IN = 0.0;

    // FLOWER SETTINGS
    public static final double FLOWER_UP_POWER = -0.8;
    public static final double FLOWER_DOWN_POWER = 0.3;
    public static final double FLOWER_DOWN_TIME_SEC = 1; // Original 1 second
    public static final double FLOWER_UP_TIMEOUT_SEC = 2.5;
    // What the flower limit switch reads when it IS pressed. true is what the code always did.
    // Run "Flower UT": if the telemetry says PRESSED while the switch is NOT pressed, change to false.
    public static final boolean FLOWER_LIMIT_PRESSED_STATE = true;

    // ALLIANCE TEAM COLORS
    public static final char RED_ALLIANCE = 'R';
    public static final char BLUE_ALLIANCE = 'B';

    // ALLIANCE APRILTAG IDS (check against the game manual)
    public static final int RED_TAG_MIN  = 30;
    public static final int RED_TAG_MAX  = 37;
    public static final int BLUE_TAG_MIN = 38;
    public static final int BLUE_TAG_MAX = 45;

    // VISION
    // A Limelight result older than this (milliseconds) is ignored, so th6e turret does not
    // keep chasing an old picture if the camera drops out.
    public static final long VISION_STALE_MS = 250;

    // SHOOTER PIDF (moved here from the OpMode so every OpMode uses the same tuning)
    public static final double SHOOTER_P = 1.3;//originally 1.75
    public static final double SHOOTER_I = 0.005;
    public static final double SHOOTER_D = 0.035; //originally 0.025
    public static final double SHOOTER_F = 17.4;//originally 13.5 now 15

    // RGB turns red when the shooter is this many ticks/sec ABOVE its target
    public static final double SHOOTER_TOO_FAST_MARGIN = 40.0;

    // ALLIANCE USED WHEN AN OPMODE DOES NOT CHOOSE ONE
    public static final char DEFAULT_ALLIANCE = BLUE_ALLIANCE;
    public static final int BLUE_PIPELINE = 7;
    public static final int RED_PIPELINE = 8;

    // COLOR SENSORS
    public static final float POLLEN_MIN_HUE = 80;
    public static final float POLLEN_MAX_HUE = 115;
    public static final float POLLEN_MIN_SATURATION = 0.50f;
    public static final float POLLEN_MIN_VALUE = 0.02f;
    public static final float POLLEN_GAIN = 12;
    public static final double POLLEN_HOLD_SECONDS = 2.0;

    // HARDWARE SETTINGS (must match the robot configuration EXACTLY, capitals included)
    public static final String KICKER = "kicker";
    public static final String GATE = "shooterGate";
    public static final String LEFTFRONT = "frontDriveLeft";
    public static final String LEFTBACK = "backDriveLeft";
    public static final String RIGHTFRONT = "frontDriveRight";
    public static final String RIGHTBACK = "backDriveRight";
    public static final String FLOWERLEFT = "flowerLeft";
    public static final String FLOWERRIGHT = "flowerRight";
    public static final String FLOWERLIMIT= "flowerLimit";
    public static final String LIMELIGHT = "limelight";
    public static final String PINPOINT = "pinpoint";

    //Expansion Hub
    public static final String INTAKE = "intakeMotor";
    public static final String TURRETSPIN = "turret";
    public static final String FLYWHEEL = "flywheel";
    public static final String FLYWHEELBOOSTER = "flywheelBooster";
    public static final String RGBFW = "rgbFW";
    public static final String RGBCAM ="rgbCAM";
    public static final String POLLEN1_GREEN = "pollen1Green";
    public static final String POLLEN1_RED = "pollen1Red";

    public static final String POLLEN2_GREEN = "pollen2Green";
    public static final String POLLEN2_RED = "pollen2Red";
    public static final String LEDLIGHTSTRIP = "LEDLightStrip";
    public static final String TURRETFRONTLIMIT = "turretFrontLimit";
    public static final String TURRETREARLIMIT = "turretRearLimit";
    public static final String INTAKECOLOR = "intakeColor";
    public static final String SHOOTERCOLOR = "shooterColor";

}