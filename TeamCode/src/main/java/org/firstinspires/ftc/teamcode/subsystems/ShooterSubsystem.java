
package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TICKS_PER_REV;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The turret flywheel.
 *
 *   shooter.setTargetVelocity(1200);     // ticks per second; 0 = off; negative = reverse
 *   shooter.changeTargetVelocity(10);    // nudge the target up or down
 *   shooter.update();                    // call EVERY loop: this is what drives the motor
 *
 *   if (shooter.isAtTarget()) { ... }    // safe to shoot
 *
 * HOW IT HOLDS SPEED: when the flywheel is far below target it gets full power to catch up
 * fast ("bang-bang"). Once it is close, the motor's PIDF controller takes over to hold the
 * speed steady. BANG_ENTER and BANG_EXIT in ByteBanditsConstants set where each one starts.
 *
 * Robot configuration name: "turretFlywheel".
 */
public class ShooterSubsystem {

    private final DcMotorEx motor;
    private final ElapsedTime spinUpTimer = new ElapsedTime();

    private double targetVelocity = 0.0;      // signed: negative means reverse
    private double measuredVelocity = 0.0;    // always positive
    private boolean bangActive = false;

    // Spin-up timing: how long from "shooter turned on" to "first at target"
    private boolean timing = false;
    private boolean reachedTarget = false;
    private double timeToTarget = 0.0;
    private boolean adjustedThisLoop = false;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "turretFlywheel");
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F));
    }

    // =====================================================================================
    // CHOOSING THE SPEED
    // =====================================================================================

    /** Target speed in ticks per second. 0 turns the shooter off; negative runs it in reverse. */
    public void setTargetVelocity(double ticksPerSec) {
        targetVelocity = ticksPerSec;
        adjustedThisLoop = true;
    }

    /** Add to (or subtract from) the target speed. */
    public void changeTargetVelocity(double deltaTicksPerSec) {
        setTargetVelocity(targetVelocity + deltaTicksPerSec);
    }

    // =====================================================================================
    // DRIVING THE MOTOR  (call every loop)
    // =====================================================================================

    public void update() {
        double target = Math.abs(targetVelocity);
        double velocityNow = motor.getVelocity();

        if (isRunning() && targetVelocity > 0) {
            // Hysteresis: full power when far below target, PIDF once close.
            if (velocityNow < target - BANG_ENTER) {
                bangActive = true;
            } else if (velocityNow > target - BANG_EXIT) {
                bangActive = false;
            }

            if (bangActive) {
                motor.setPower(1.0);            // bang-bang: catch up
            } else {
                motor.setVelocity(target);      // PIDF: hold
            }

        } else if (isRunning()) {
            bangActive = false;
            motor.setVelocity(-target);         // reverse: PIDF only

        } else {
            bangActive = false;
            motor.setVelocity(0.0);
        }

        measuredVelocity = Math.abs(motor.getVelocity());

        // ---- spin-up timing ----
        if (isRunning() && !timing) {           // shooter just turned on: start the clock
            spinUpTimer.reset();
            timing = true;
            reachedTarget = false;
            timeToTarget = 0.0;
        }
        // Save the first time we reach the target, but not while the driver is still changing it.
        if (isAtTarget() && timing && !reachedTarget && !adjustedThisLoop) {
            timeToTarget = spinUpTimer.seconds();
            reachedTarget = true;
        }
        if (!isRunning()) {                     // off: the next start begins a new timing run
            timing = false;
        }
        adjustedThisLoop = false;
    }

    public void stop() {
        targetVelocity = 0.0;
        bangActive = false;
        motor.setVelocity(0.0);
    }

    // =====================================================================================
    // READING THE SHOOTER
    // =====================================================================================

    public boolean isRunning() {
        return targetVelocity != 0.0;
    }

    /** True when the measured speed is within SHOOTER_RGB_TOLERANCE of the target. */
    public boolean isAtTarget() {
        return isRunning()
                && Math.abs(measuredVelocity - Math.abs(targetVelocity)) <= SHOOTER_RGB_TOLERANCE;
    }

    /** True when the flywheel is more than SHOOTER_TOO_FAST_MARGIN above the target. */
    public boolean isTooFast() {
        return isRunning()
                && measuredVelocity > Math.abs(targetVelocity) + SHOOTER_TOO_FAST_MARGIN;
    }

    /** The target the driver selected, signed (ticks per second). */
    public double getTargetVelocity() {
        return targetVelocity;
    }

    /** Measured speed in ticks per second, always positive. */
    public double getVelocity() {
        return measuredVelocity;
    }

    public double getRpm() {
        return (measuredVelocity / TICKS_PER_REV) * 60.0;
    }

    public double getTargetRpm() {
        return (Math.abs(targetVelocity) / TICKS_PER_REV) * 60.0;
    }

    public boolean isBangBangActive() {
        return bangActive;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter Selected Target", "%.0f ticks/sec", targetVelocity);
        telemetry.addData("Shooter Measured RPM", "%.1f", getRpm());
        telemetry.addData("Shooter Measured Velocity", "%.1f ticks/sec", measuredVelocity);
        telemetry.addData("Bang-Bang", bangActive ? "FULL POWER" : "PIDF");

        if (reachedTarget) {
            telemetry.addData("Time Until RGB Green", "%.2f seconds", timeToTarget);
        } else if (isRunning()) {
            telemetry.addData("Time Until RGB Green", "Timing... %.2f seconds", spinUpTimer.seconds());
        } else {
            telemetry.addData("Time Until RGB Green", "Waiting for shooter");
        }

        telemetry.addData("Shooter Target RPM", "%.1f RPM", getTargetRpm());
    }
}


