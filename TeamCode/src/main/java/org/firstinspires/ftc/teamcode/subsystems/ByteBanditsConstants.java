
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class ByteBanditsConstants {

    // HARDWARE CONSTANTS
    public static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    public static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    public static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    // TURRET SOFTWARE LIMITS & TUNIG
    public static final double MIN_ANGLE_DEG = -90.0;
    public static final double MAX_ANGLE_DEG =  90.0;
    public static final double MANUAL_POWER  =  0.25; // Speed for X/A/B preset moves
    public static final double AIM_TOLERANCE =  1.0;  // Deadband in degrees to prevent jitter
    public static final double KP_AIM        =  0.015; // Proportional gain for Limelight tracking (tune as needed)- The offset between Limelight and turret
    public static final double MIN_AIM_POWER =  0.06; // Minimum power to overcome turret friction
    public static final double MAX_AIM_POWER =  0.35; // Max auto-aim speed
    public static final DcMotorSimple.Direction SHOOTERFW_DIRECTION =  DcMotorSimple.Direction.FORWARD;
    // HOMING VARIABLES
    // Positive power must turn the turret toward positive degrees (to the right, seen from above).
    // The switch trips at the EDGE of the magnet, not its center, so the turret may be a degree
    // or two off straight-ahead when it trips. Measure that and put it in HOME_ANGLE_DEG.
    public static final double HOME_ANGLE_DEG  = -2.0; // turret angle at the moment the switch trips; 0 = straight ahead
    public static final double HOMING_POWER    = 0.25; // creep speed while searching (always positive here)
    public static final double SEARCH_DEG      = 90.0; // how far to look each way from the starting position
    public static final double HOMING_TIMEOUT  = 3.0;  // seconds before we give up

    // BANG-BANG HYSTERESIS
    // Full power turns ON when velocity < target - BANG_ENTER
    // Full power turns OFF (PIDF takes over) when velocity > target - BANG_EXIT
    public static final double BANG_ENTER = 150.0;
    public static final double BANG_EXIT = 80.0;

    // SHOOTER SPEED MODES
    public static final double[] SHOOTER_SPEEDS = {
            1170.0, 1180.0, 1200.0, 1220.0
    };

    // RGB tolerance: +/- 25 ticks/sec
    public static final double SHOOTER_RGB_TOLERANCE = 25.0;

    // SHOOTER SPECIFICATIONS
    public static final double TICKS_PER_REV = 537.7;  // 5203 312 RPM (13.7:1)
    public static final double MAX_RPM = 312.0;
    public static final double SHOOTER_SPEED_LIMIT = 0.50;
    public static final double MAX_TICKS_PER_SEC = ((MAX_RPM * TICKS_PER_REV) / 60.0) * SHOOTER_SPEED_LIMIT;
    public static final double Y_BUTTON_POWER = 0.60;
    public static final double TRIGGER_MODE_MAX_POWER = 1.0;
    public static final double TRIGGER_DEADBAND = 0.05;

    // RGB SETTINGS
    public static final double CYAN = 0.56;
    public static final double GREEN = 0.50;
    public static final double RED = 0.67; // Adjust if your RGB pod uses a different red position

    // SHOOTER GATE
    public static final double GATE_OUT = 0.3;
    public static final double GATE_IN = 0.0;

    // KICKER SETTINGS
    public static final double KICKER_OUT = 0.35;
    public static final double KICKER_IN = 0.0;

    // FLOWER SETTINGS
    public static final double FLOWER_UP_POWER = -0.8;
    public static final double FLOWER_DOWN_POWER = 0.3;
    public static final double FLOWER_DOWN_TIME_SEC = 1; // Original 1 second
    public static final double FLOWER_UP_TIMEOUT_SEC = 2.5;

    // ALLIANCE TEAM COLORS
    public static final char RED_ALLIANCE = 'R';
    public static final char BLUE_ALLIANCE = 'B';

    // SHOOTER PIDF (moved here from the OpMode so every OpMode uses the same tuning)
    public static final double SHOOTER_P = 1.75;
    public static final double SHOOTER_I = 0.005;
    public static final double SHOOTER_D = 0.025;
    public static final double SHOOTER_F = 13.5;

    // RGB turns red when the shooter is this many ticks/sec ABOVE its target
    public static final double SHOOTER_TOO_FAST_MARGIN = 40.0;

    // ALLIANCE USED WHEN AN OPMODE DOES NOT CHOOSE ONE
    public static final char DEFAULT_ALLIANCE = BLUE_ALLIANCE;

    //HARDWARE SETTINGS
    public static final String KICKER = "kicker";
    public static final String GATE = "shootergate";
    public static final String LEFTFRONT = "leftFrontDrive";
    public static final String LEFTBACK = "leftFrontDrive";
    public static final String RIGHTFRONT = "rightFrontDrive";
    public static final String RIGHTBACK = "rightBackDrive";
    public static final String TURRETSPIN = "turret";
    public static final String TURRETFW = "turretFlywheel";
    public static final String TURRETINTAKE = "turretIntake";
    public static final String TURRETLIMIT = "limit";
    public static final String LEFTFLOWER = "leftFlower";
    public static final String RIGHTFLOWER = "rightFlower";
    public static final String FLOWERLIMIT= "flowerLimit";
    public static final String INTAKE = "intakeMotor";
}

