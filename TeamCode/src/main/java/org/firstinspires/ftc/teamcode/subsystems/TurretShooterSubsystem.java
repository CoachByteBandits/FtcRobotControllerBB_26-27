
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

public class TurretShooterSubsystem {

    // Flywheel constants
    private static final double FW_MOTOR_TPR = 28.0;
    private static final double FW_MAX_TICKS_PER_SEC = 2700.0;
    private static final double FW_READY_TOLERANCE_TPS = 75.0;

    // Limelight geometry
    private static final double CAMERA_HEIGHT_IN = 11.5;
    private static final double TAG_HEIGHT_IN = 39.0;
    private static final double CAMERA_PITCH_DEG = 28.0;

    // Distance calibration
    private static final double[] DIST_TABLE_IN = {24.0, 48.0, 72.0, 96.0, 120.0};
    private static final double[] VEL_TABLE_TPS = {1550.0, 1800.0, 2050.0, 2320.0, 2600.0};
    private static final double DEFAULT_SHOT_TPS = 1950.0;

    // Hardware
    private final DcMotorEx turretMotor;
    private final DcMotorEx flywheelMotor;
    private final DcMotor intakeMotor;
    private final MagnetLimitSubsystem limitSwitch;
    private final LimelightSubsystem vision;

    // State
    private char allianceColor = 'R';
    private boolean homed = false;
    private double targetAngleDeg = HOME_ANGLE_DEG;
    private double targetFlywheelTps = 0.0;
    private double lastTx = 0.0;
    private double lastDistanceIn = 0.0;
    private boolean targetVisible = false;

    // Feeder
    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean isFeedingPulse = false;
    private static final double FEED_PULSE_DURATION_S = 0.15;
    private static final double FEED_POWER = -0.35;

    public TurretShooterSubsystem(HardwareMap hardwareMap, LimelightSubsystem vision, char allianceColor, DcMotorSimple.Direction flywheelDirection) {
        this.vision = vision;
        this.allianceColor = Character.toUpperCase(allianceColor);

        turretMotor = hardwareMap.get(DcMotorEx.class, TURRETSPIN);
        flywheelMotor = hardwareMap.get(DcMotorEx.class, TURRETFW);
        intakeMotor = hardwareMap.get(DcMotor.class, TURRETINTAKE);
        limitSwitch = new MagnetLimitSubsystem(hardwareMap, TURRETLIMIT);

        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheelMotor.setDirection(flywheelDirection);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setAlliance(char allianceColor) {
        this.allianceColor = Character.toUpperCase(allianceColor);
    }

    public boolean homeTurret(Telemetry telemetry) {
        if (limitSwitch.isTriggered()) {
            zeroTurretEncoder();
            homed = true;
            return true;
        }

        ElapsedTime timeout = new ElapsedTime();
        int maxSearchTicks = (int)(SEARCH_DEG * TICKS_PER_DEGREE);

        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setPower(HOMING_POWER);

        while (!Thread.currentThread().isInterrupted() && !limitSwitch.isTriggered()) {
            if (turretMotor.getCurrentPosition() >= maxSearchTicks || timeout.seconds() > HOMING_TIMEOUT) {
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

        timeout.reset();
        turretMotor.setPower(-HOMING_POWER);

        while (!Thread.currentThread().isInterrupted() && !limitSwitch.isTriggered()) {
            if (turretMotor.getCurrentPosition() <= -maxSearchTicks || timeout.seconds() > HOMING_TIMEOUT) {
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

            if (Math.abs(lastTx) > AIM_TOLERANCE) {
                aimPower = (-lastTx * KP_AIM) + (Math.signum(-lastTx) * MIN_AIM_POWER);
                aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
            }
        }

        if ((currentAngleDeg >= MAX_ANGLE_DEG && aimPower > 0) ||
                (currentAngleDeg <= MIN_ANGLE_DEG && aimPower < 0)) {
            aimPower = 0.0;
        }

        turretMotor.setPower(aimPower);
        targetAngleDeg = Range.clip(currentAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    public void holdAngle(double angleDeg) {
        targetVisible = false;
        targetAngleDeg = Range.clip(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);

        int targetTicks = (int)Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);

        if (turretMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            turretMotor.setTargetPosition(targetTicks);
            turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        turretMotor.setTargetPosition(targetTicks);
        turretMotor.setPower(MANUAL_POWER);
    }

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

    public void triggerFeedPulse() {
        if (!isFeedingPulse) {
            isFeedingPulse = true;
            feedTimer.reset();
        }
    }

    public void autoFireWhenReady() {
        if (isReadyToShoot()) {
            triggerFeedPulse();
        }
    }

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
        return targetVisible && Math.abs(lastTx) <= AIM_TOLERANCE;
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
