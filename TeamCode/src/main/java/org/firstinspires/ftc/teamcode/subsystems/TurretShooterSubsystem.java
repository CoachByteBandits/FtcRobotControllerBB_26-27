package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Reusable Turret + Flywheel + Feeder subsystem for FTC 2026-2027 BIOBUZZ.
 * Supports alliance-specific AprilTag filtering, non-blocking homing,
 * proportional Limelight auto-aim, and distance-interpolated flywheel velocity control.
 */
public class TurretShooterSubsystem {

    // =========================================================================
    // 1. Mechanical & Hardware Constants
    // =========================================================================
    private static final double TURRET_MOTOR_TPR  = 537.7; // goBILDA 5203 312 RPM (13.7:1)
    private static final double TURRET_GEAR_RATIO = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    private static final double TICKS_PER_DEGREE  = (TURRET_MOTOR_TPR * TURRET_GEAR_RATIO) / 360.0;

    // Flywheel motor: goBILDA 6000 RPM bare motor = 28 ticks/rev (adjust if geared)
    private static final double FW_MOTOR_TPR      = 28.0;
    private static final double FW_MAX_TICKS_PER_SEC = 2700.0; // ~5785 RPM safe ceiling
    private static final double FW_READY_TOLERANCE_TPS = 75.0; // Allowed RPM/TPS error before firing

    // =========================================================================
    // 2. Turret Limits & Control Gains
    // =========================================================================
    private static final double MIN_ANGLE_DEG     = -90.0;
    private static final double MAX_ANGLE_DEG     =  90.0;
    private static final double MANUAL_POWER      =  0.25;
    private static final double AIM_TOLERANCE_DEG =  1.2;
    private static final double KP_AIM            =  0.015;
    private static final double MIN_AIM_POWER     =  0.06;
    private static final double MAX_AIM_POWER     =  0.30;

    // Homing constants
    private static final double HOME_ANGLE_DEG    = -2.0;
    private static final double HOMING_POWER      =  0.25;
    private static final double SEARCH_DEG        =  90.0;
    private static final double HOMING_TIMEOUT_S  =  3.0;

    // =========================================================================
    // 3. Limelight Geometry & Empirical Distance -> Flywheel Velocity Table
    //    CALIBRATE THESE VALUES ON YOUR FIELD!
    // =========================================================================
    private static final double CAMERA_HEIGHT_IN  = 11.5; // Floor to center of Limelight lens
    private static final double TAG_HEIGHT_IN     = 39.0; // Floor to center of HIVE AprilTag cluster
    private static final double CAMERA_PITCH_DEG  = 28.0; // Upward tilt angle of Limelight lens

    // Calibration points: Distance (inches) -> Flywheel Velocity (ticks/sec)
    // Example for 28 ticks/rev motor: 2100 TPS = 4500 RPM
    private static final double[] DIST_TABLE_IN = {  24.0,   48.0,   72.0,   96.0,  120.0 };
    private static final double[] VEL_TABLE_TPS = { 1550.0, 1800.0, 2050.0, 2320.0, 2600.0 };
    private static final double DEFAULT_SHOT_TPS = 1950.0; // Fallback if tag isn't visible

    // =========================================================================
    // 4. Hardware & State
    // =========================================================================
    private final DcMotorEx turretMotor;
    private final DcMotorEx flywheelMotor;
    private final DcMotor intakeMotor;
    private final MagnetLimitSubsystem limitSwitch;
    private final LimelightSubsystem vision;

    private char allianceColor = 'R'; // 'R' or 'B'
    private boolean homed = false;
    private double targetAngleDeg = HOME_ANGLE_DEG;
    private double targetFlywheelTps = 0.0;
    private double lastTx = 0.0;
    private double lastDistanceIn = 0.0;
    private boolean targetVisible = false;

    // Non-blocking feed pulse state
    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean isFeedingPulse = false;
    private static final double FEED_PULSE_DURATION_S = 0.15;
    private static final double FEED_POWER = -0.35;

    public TurretShooterSubsystem(HardwareMap hardwareMap, LimelightSubsystem vision, char allianceColor, DcMotorSimple.Direction flywheelDirection) {
        this.vision = vision;
        this.allianceColor = Character.toUpperCase(allianceColor);

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "turretFlywheel");
        intakeMotor = hardwareMap.get(DcMotor.class, "turretIntake");
        limitSwitch = new MagnetLimitSubsystem(hardwareMap, "limit");

        // Configure Turret Motor
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Configure Flywheel Motor for Closed-Loop Velocity Control
        flywheelMotor.setDirection(flywheelDirection);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Optional: Tune PIDF for faster flywheel recovery between shots
        // flywheelMotor.setVelocityPIDFCoefficients(10.0, 0.0, 2.0, 13.5);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setAlliance(char allianceColor) {
        this.allianceColor = Character.toUpperCase(allianceColor);
    }

    /**
     * Blocking homing routine — call right after waitForStart() (in AUTO or TELEOP).
     */
    public boolean homeTurret(Telemetry telemetry) {
        if (limitSwitch.isTriggered()) {
            zeroTurretEncoder();
            homed = true;
            return true;
        }

        ElapsedTime timeout = new ElapsedTime();
        int maxSearchTicks = (int) (SEARCH_DEG * TICKS_PER_DEGREE);

        // Phase 1: Sweep right (positive ticks)
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setPower(HOMING_POWER);
        while (!Thread.currentThread().isInterrupted() && !limitSwitch.isTriggered()) {
            if (turretMotor.getCurrentPosition() >= maxSearchTicks || timeout.seconds() > HOMING_TIMEOUT_S) {
                break;
            }
            if (telemetry != null) {
                telemetry.addLine("Homing turret right...");
                telemetry.addData("Pos", turretMotor.getCurrentPosition());
                telemetry.update();
            }
        }

        if (limitSwitch.isTriggered()) {
            turretMotor.setPower(0);
            sleepQuietly(50);
            zeroTurretEncoder();
            homed = true;
            return true;
        }

        // Phase 2: Sweep left (negative ticks)
        timeout.reset();
        turretMotor.setPower(-HOMING_POWER);
        while (!Thread.currentThread().isInterrupted() && !limitSwitch.isTriggered()) {
            if (turretMotor.getCurrentPosition() <= -maxSearchTicks || timeout.seconds() > HOMING_TIMEOUT_S) {
                turretMotor.setPower(0);
                if (telemetry != null) {
                    telemetry.addLine("TURRET HOMING FAILED");
                    telemetry.update();
                }
                homed = false;
                return false;
            }
            if (telemetry != null) {
                telemetry.addLine("Homing turret left...");
                telemetry.addData("Pos", turretMotor.getCurrentPosition());
                telemetry.update();
            }
        }

        turretMotor.setPower(0);
        sleepQuietly(50);
        if (limitSwitch.isTriggered()) {
            zeroTurretEncoder();
            homed = true;
            return true;
        }
        return false;
    }

    // =========================================================================
    // Turret Aiming Methods (Call one per loop cycle)
    // =========================================================================

    /**
     * Tracks the alliance HIVE AprilTag using Limelight tx.
     */
    public void autoAim() {
        if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        double currentAngleDeg = getCurrentAngleDeg();
        double aimPower = 0.0;
        targetVisible = false;
        lastTx = 0.0;

        if (vision.hasValidTarget() && vision.hasMyAllianceTags(allianceColor)) {
            targetVisible = true;
            lastTx = vision.getTx();
            lastDistanceIn = estimateDistanceInches(vision.getTy());

            if (Math.abs(lastTx) > AIM_TOLERANCE_DEG) {
                // Flip sign of lastTx here if turret turns away from the HIVE
                aimPower = (-lastTx * KP_AIM) + (Math.signum(-lastTx) * MIN_AIM_POWER);
                aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
            }
        }

        // Enforce soft limits so cables never wrap
        if ((currentAngleDeg >= MAX_ANGLE_DEG && aimPower > 0) ||
            (currentAngleDeg <= MIN_ANGLE_DEG && aimPower < 0)) {
            aimPower = 0.0;
        }

        turretMotor.setPower(aimPower);
        targetAngleDeg = Range.clip(currentAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    /**
     * Holds a target angle in degrees using RUN_TO_POSITION.
     */
    public void holdAngle(double angleDeg) {
        targetVisible = false;
        targetAngleDeg = Range.clip(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);

        if (turretMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            int holdTicks = (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
            turretMotor.setTargetPosition(holdTicks);
            turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        int targetTicks = (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
        turretMotor.setTargetPosition(targetTicks);
        turretMotor.setPower(MANUAL_POWER);
    }

    // =========================================================================
    // Flywheel & Shooting Control Methods
    // =========================================================================

    /**
     * Dynamically sets flywheel speed based on Limelight ty distance.
     * Falls back to DEFAULT_SHOT_TPS if no alliance tag is currently visible.
     */
    public void spinFlywheelAuto() {
        double desiredTps = DEFAULT_SHOT_TPS;
        if (vision.hasValidTarget() && vision.hasMyAllianceTags(allianceColor)) {
            lastDistanceIn = estimateDistanceInches(vision.getTy());
            desiredTps = interpolateVelocityTps(lastDistanceIn);
        }
        setFlywheelVelocityTps(desiredTps);
    }

    public void setFlywheelVelocityTps(double ticksPerSec) {
        targetFlywheelTps = Range.clip(ticksPerSec, 0.0, FW_MAX_TICKS_PER_SEC);
        flywheelMotor.setVelocity(targetFlywheelTps);
    }

    public void stopFlywheel() {
        targetFlywheelTps = 0.0;
        flywheelMotor.setVelocity(0.0);
    }

    /**
     * Triggers a non-blocking single-shot feed pulse.
     */
    public void triggerFeedPulse() {
        if (!isFeedingPulse) {
            isFeedingPulse = true;
            feedTimer.reset();
        }
    }

    /**
     * Automated fire-when-ready: triggers a feed pulse ONLY when the turret is locked
     * on target AND the flywheel has reached its target velocity.
     */
    public void autoFireWhenReady() {
        if (isReadyToShoot()) {
            triggerFeedPulse();
        }
    }

    /**
     * Call once per loop cycle to service non-blocking feeder pulses.
     */
    public void updateFeeder() {
        if (isFeedingPulse) {
            if (feedTimer.seconds() < FEED_PULSE_DURATION_S) {
                intakeMotor.setPower(FEED_POWER);
            } else {
                intakeMotor.setPower(0.0);
                isFeedingPulse = false;
            }
        } else {
            intakeMotor.setPower(0.0);
        }
    }

    public void setIntakePower(double power) {
        if (!isFeedingPulse) {
            intakeMotor.setPower(power);
        }
    }

    // =========================================================================
    // Distance Math, Readiness Checks & Telemetry
    // =========================================================================

    public double estimateDistanceInches(double tyDeg) {
        double totalAngleRad = Math.toRadians(CAMERA_PITCH_DEG + tyDeg);
        if (Math.abs(Math.tan(totalAngleRad)) < 1e-4) return 0.0;
        return (TAG_HEIGHT_IN - CAMERA_HEIGHT_IN) / Math.tan(totalAngleRad);
    }

    private double interpolateVelocityTps(double distanceIn) {
        if (distanceIn <= DIST_TABLE_IN[0]) return VEL_TABLE_TPS[0];
        int lastIdx = DIST_TABLE_IN.length - 1;
        if (distanceIn >= DIST_TABLE_IN[lastIdx]) return VEL_TABLE_TPS[lastIdx];

        for (int i = 0; i < lastIdx; i++) {
            if (distanceIn >= DIST_TABLE_IN[i] && distanceIn <= DIST_TABLE_IN[i + 1]) {
                double t = (distanceIn - DIST_TABLE_IN[i]) / (DIST_TABLE_IN[i + 1] - DIST_TABLE_IN[i]);
                return VEL_TABLE_TPS[i] + t * (VEL_TABLE_TPS[i + 1] - VEL_TABLE_TPS[i]);
            }
        }
        return DEFAULT_SHOT_TPS;
    }

    public boolean isAimed() {
        return targetVisible && Math.abs(lastTx) <= AIM_TOLERANCE_DEG;
    }

    public boolean isFlywheelAtSpeed() {
        return targetFlywheelTps > 100.0 && Math.abs(targetFlywheelTps - flywheelMotor.getVelocity()) <= FW_READY_TOLERANCE_TPS;
    }

    public boolean isReadyToShoot() {
        return isAimed() && isFlywheelAtSpeed();
    }

    public double getCurrentAngleDeg() {
        return HOME_ANGLE_DEG + (turretMotor.getCurrentPosition() / TICKS_PER_DEGREE);
    }

    public void sendTelemetry(Telemetry telemetry) {
        telemetry.addData("Alliance", allianceColor);
        telemetry.addData("Turret Homed", homed);
        telemetry.addData("Turret Angle (Cur / Tgt)", "%.1f / %.1f deg", getCurrentAngleDeg(), targetAngleDeg);
        telemetry.addData("HIVE Visible / Aimed", "%b / %b (tx: %.2f)", targetVisible, isAimed(), lastTx);
        telemetry.addData("Est. Distance (in)", "%.1f", lastDistanceIn);
        telemetry.addData("Flywheel TPS (Cur / Tgt)", "%.0f / %.0f", flywheelMotor.getVelocity(), targetFlywheelTps);
        telemetry.addData("Ready to Shoot", isReadyToShoot());
    }

    private void zeroTurretEncoder() {
        turretMotor.setPower(0);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void sleepQuietly(long ms) {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}