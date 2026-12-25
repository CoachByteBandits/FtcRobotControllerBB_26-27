package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The turret: motor, magnetic home switch, homing, auto-aim, and preset angles.
 * Every number it uses comes from ByteBanditsConstants.
 *
 * HOW TO USE IT IN ANY OPMODE
 *
 *   TurretSubsystem turret = new TurretSubsystem(hardwareMap);   // in init
 *   turret.home(this);                                           // once, in init or after start
 *
 *   // then, every loop, call exactly ONE of these two:
 *   turret.autoAim(hasTarget, tx);     // track a tag using the Limelight's tx
 *   turret.holdTargetAngle();          // hold the preset angle
 *
 *   // change the preset angle any time with:
 *   turret.setTargetAngle(0);   turret.nudge(5);   turret.nudge(-5);
 *
 * ANGLES: 0 = straight ahead, positive = to the right (seen from above).
 * The encoder is zeroed at the magnet, which sits at HOME_ANGLE_DEG.
 *
 * BEFORE HOMING: point the turret roughly forward. Homing sweeps up to SEARCH_DEG each way
 * from wherever the turret starts, so a turret that starts far off-center can reach the wires.
 */
public class TurretSubsystem {

    private final DcMotorEx motor;
    private final MagnetLimitSubsystem limit;

    private boolean homed = false;
    private double targetAngleDeg = 0.0;
    private boolean autoAiming = false;
    private boolean onTarget = false;
    private double lastAimPower = 0.0;

    /** Uses the standard configuration names: "turret" (motor) and "limit" (magnet switch). */
    public TurretSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, "turret", "limit");
    }

    public TurretSubsystem(HardwareMap hardwareMap, String motorName, String limitName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        limit = new MagnetLimitSubsystem(hardwareMap, limitName);

        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // =====================================================================================
    // HOMING
    // =====================================================================================

    /**
     * Find the magnet and zero the encoder there. Works in init or after start.
     *
     * Sweeps right up to SEARCH_DEG from the starting position, then left up to SEARCH_DEG
     * the other side of it. Returns false if the magnet was never found; the turret then
     * stays disabled until home() succeeds or zeroHere() is called.
     */
    public boolean home(LinearOpMode opMode) {
        homed = false;

        if (limit.isTriggered()) {
            zeroEncoder();
            homed = true;
            return true;
        }

        ElapsedTime timeout = new ElapsedTime();
        int maxSearchTicks = (int) (SEARCH_DEG * TICKS_PER_DEGREE);
        int startTicks = motor.getCurrentPosition();

        // Phase 1: sweep right (positive ticks)
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(HOMING_POWER);
        while (!opMode.isStopRequested() && !limit.isTriggered()) {
            int moved = motor.getCurrentPosition() - startTicks;
            if (moved >= maxSearchTicks || timeout.seconds() > HOMING_TIMEOUT) break;
            opMode.telemetry.addLine("Turret homing right...");
            opMode.telemetry.addData("Moved (ticks)", moved);
            opMode.telemetry.update();
        }
        motor.setPower(0);

        // Phase 2: sweep left (negative ticks)
        if (!limit.isTriggered()) {
            timeout.reset();
            motor.setPower(-HOMING_POWER);
            while (!opMode.isStopRequested() && !limit.isTriggered()) {
                int moved = motor.getCurrentPosition() - startTicks;
                if (moved <= -maxSearchTicks || timeout.seconds() > HOMING_TIMEOUT) break;
                opMode.telemetry.addLine("Turret homing left...");
                opMode.telemetry.addData("Moved (ticks)", moved);
                opMode.telemetry.update();
            }
            motor.setPower(0);
        }

        opMode.sleep(50);   // let the turret settle before reading the switch one last time

        if (limit.isTriggered()) {
            zeroEncoder();
            homed = true;
        } else {
            opMode.telemetry.addLine("TURRET HOMING FAILED");
            opMode.telemetry.update();
        }
        return homed;
    }

    /**
     * Skip the search and declare "the turret is at the magnet right now".
     * Only use this after lining the turret up on the magnet by hand.
     */
    public void zeroHere() {
        zeroEncoder();
        homed = true;
    }

    private void zeroEncoder() {
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        targetAngleDeg = HOME_ANGLE_DEG;   // hold where we are
    }

    // =====================================================================================
    // AUTO-AIM  (call every loop while tracking a tag)
    // =====================================================================================

    /**
     * Turn toward the tag using the Limelight's tx.
     *
     * @param hasTarget true if the camera sees the tag you want this loop
     * @param tx        the tag's horizontal offset in degrees (ignored when hasTarget is false)
     */
    public void autoAim(boolean hasTarget, double tx) {
        autoAiming = true;
        onTarget = hasTarget && Math.abs(tx) <= AIM_TOLERANCE;

        if (!homed) {            // without a home position the wire limits mean nothing
            motor.setPower(0);
            lastAimPower = 0;
            return;
        }

        if (motor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        double currentAngleDeg = getCurrentAngleDeg();
        double aimPower = 0.0;

        if (hasTarget && Math.abs(tx) > AIM_TOLERANCE) {
            // Flip BOTH signs below ONLY if the turret rotates away from the tag.
            aimPower = (-tx * KP_AIM) + (Math.signum(-tx) * MIN_AIM_POWER);
            aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
        }

        // Software rotation limits so the cables never wrap.
        if ((currentAngleDeg >= MAX_ANGLE_DEG && aimPower > 0)
                || (currentAngleDeg <= MIN_ANGLE_DEG && aimPower < 0)) {
            aimPower = 0.0;
        }

        motor.setPower(aimPower);
        lastAimPower = aimPower;

        // Remember where we are pointing, so holdTargetAngle() keeps this angle
        // when the driver lets go of the auto-aim button.
        targetAngleDeg = Range.clip(currentAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    // =====================================================================================
    // PRESET ANGLES  (call holdTargetAngle() every loop when not auto-aiming)
    // =====================================================================================

    /** Choose the angle to hold. 0 = straight ahead. Clipped to the software limits. */
    public void setTargetAngle(double angleDeg) {
        targetAngleDeg = Range.clip(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    /** Move the target by this many degrees (negative = left). */
    public void nudge(double deltaDeg) {
        setTargetAngle(targetAngleDeg + deltaDeg);
    }

    /** Drive to the target angle and hold it there using RUN_TO_POSITION. */
    public void holdTargetAngle() {
        autoAiming = false;
        onTarget = false;

        if (!homed) {
            motor.setPower(0);
            return;
        }

        motor.setTargetPosition(angleToTicks(targetAngleDeg));   // must be set before RUN_TO_POSITION
        if (motor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        motor.setPower(MANUAL_POWER);
    }

    // =====================================================================================
    // READING THE TURRET
    // =====================================================================================

    /** Where the turret points now, in degrees. Only meaningful once homed. */
    public double getCurrentAngleDeg() {
        return motor.getCurrentPosition() / TICKS_PER_DEGREE + HOME_ANGLE_DEG;
    }

    public double getTargetAngleDeg() {
        return targetAngleDeg;
    }

    public int getCurrentTicks() {
        return motor.getCurrentPosition();
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean isMagnetTriggered() {
        return limit.isTriggered();
    }

    /** True while auto-aiming with the tag inside AIM_TOLERANCE. Use it to decide when to shoot. */
    public boolean isOnTarget() {
        return onTarget;
    }

    /** True if the turret is sitting at a software limit, so the driver should turn the robot. */
    public boolean isAtLimit() {
        double angle = getCurrentAngleDeg();
        return angle >= MAX_ANGLE_DEG || angle <= MIN_ANGLE_DEG;
    }

    private int angleToTicks(double angleDeg) {
        return (int) Math.round((angleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
    }

    /** Adds the turret's lines to the Driver Station. The OpMode still calls telemetry.update(). */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret Homed", homed);
        telemetry.addData("Magnet Triggered", limit.isTriggered());
        telemetry.addData("Turret Mode", autoAiming ? "AUTO-AIM" : "HOLD ANGLE");
        telemetry.addData("Turret Angle (deg)", "%.1f", getCurrentAngleDeg());
        telemetry.addData("Turret Target (deg)", "%.1f", targetAngleDeg);
        if (autoAiming) {
            telemetry.addData("Turret On Target", onTarget);
            telemetry.addData("Turret Aim Power", "%.2f", lastAimPower);
        }
    }

    public void stop() {
        if (motor.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        motor.setPower(0);
    }

    public DcMotorEx getMotor() {
        return motor;
    }
}
