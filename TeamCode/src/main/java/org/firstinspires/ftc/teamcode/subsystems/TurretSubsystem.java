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
 * The turret: motor, front and rear magnetic switches, homing, auto-aim, and preset angles.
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
 *   // (Robot.autoAimTurret() and HiveAimSubsystem.aim() make that call for you.)
 *
 *   // change the preset angle any time with:
 *   turret.setTargetAngle(0);   turret.nudge(5);   turret.nudge(-5);
 *
 * ANGLES: 0 = straight ahead, positive = to the right (seen from above).
 * The encoder is zeroed at the FRONT magnet, which sits at HOME_ANGLE_DEG.
 * The REAR magnet marks the back of the turret's travel: auto-aim never drives past it.
 *
 * BEFORE HOMING: point the turret roughly forward. Homing sweeps up to SEARCH_DEG each way
 * from wherever the turret starts, so a turret that starts far off-center can reach the wires.
 *
 * home() BLOCKS for a few seconds. Stop the drivetrain before calling it in TeleOp.
 * It works during init (before START) and after START.
 *
 * Robot configuration names: "turret", "turretFrontLimit", "turretRearLimit".
 */
public class TurretSubsystem {

    private final DcMotorEx motor;
    private final MagnetLimitSubsystem frontlimit;
    private final MagnetLimitSubsystem rearlimit;

    private boolean homed = false;
    private double targetAngleDeg = 0.0;
    private boolean autoAiming = false;
    private boolean onTarget = false;
    private double lastAimPower = 0.0;

    /** Uses the standard configuration names from ByteBanditsConstants: TURRETSPIN, TURRETFRONTLIMIT, TURRETREARLIMIT. */
    public TurretSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, TURRETSPIN, TURRETFRONTLIMIT, TURRETREARLIMIT);
    }

    public TurretSubsystem(HardwareMap hardwareMap, String motorName, String frontLimitName, String rearLimitName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
        frontlimit = new MagnetLimitSubsystem(hardwareMap, frontLimitName);
        rearlimit = new MagnetLimitSubsystem(hardwareMap, rearLimitName);

        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // =====================================================================================
    // HOMING
    // =====================================================================================

    /**
     * Find the front magnet and zero the encoder there. Works in init or after start.
     *
     *   1. Already on the magnet: zero right here.
     *   2. Sweep RIGHT (positive) up to SEARCH_DEG from the starting position.
     *   3. Not found: sweep LEFT up to SEARCH_DEG the other side of the starting position.
     *
     * Each sweep also gives up after HOMING_TIMEOUT seconds (e.g. encoder cable unplugged).
     *
     * Returns false if the magnet was never found; the turret then stays disabled until
     * home() succeeds or zeroHere() is called.
     */
    public boolean home(LinearOpMode opMode) {
        homed = false;
        if(frontlimit.isTriggered()){
            zeroHere();
            return homed;
        }

        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(HOMING_POWER);
        ElapsedTime timeout = new ElapsedTime();
        int searchTicks  = (int) (SEARCH_DEG * TICKS_PER_DEGREE);

        // Sweep right. The loops use isStopRequested() (not opModeIsActive()) so that homing
        // also works during init, before START is pressed.
        while (!opMode.isStopRequested() && !frontlimit.isTriggered()){
            if (Math.abs(motor.getCurrentPosition()) >= searchTicks || rearlimit.isTriggered()){
                break;  //Sweeping right did not find magnet, now sweeping left
            }
            opMode.telemetry.addLine("Homing right...");
            opMode.telemetry.addData("Current Pos", motor.getCurrentPosition());
            opMode.telemetry.update();
        }
        if(frontlimit.isTriggered()){
            motor.setPower(0);
            opMode.sleep(50);
            zeroHere();
            return homed;
        }
        // Sweep left
        timeout.reset();
        motor.setPower(-HOMING_POWER);
        while (!opMode.isStopRequested() && !frontlimit.isTriggered()){
            if (motor.getCurrentPosition() <= -searchTicks || rearlimit.isTriggered()){
                motor.setPower(0);
                opMode.telemetry.addLine("HOMING FAILED");
                opMode.telemetry.update();
                return false;
            }
            opMode.telemetry.addLine("Homing left...");
            opMode.telemetry.addData("Current Pos", motor.getCurrentPosition());
            opMode.telemetry.update();
        }
        motor.setPower(0);
        opMode.sleep(50);

        if (frontlimit.isTriggered()) {
            motor.setPower(0);
            opMode.sleep(50);
            zeroHere();
            return homed;
        }

        if (rearlimit.isTriggered()){
            motor.setPower(-motor.getPower());
        }
        return false;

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
            // If the turret rotates AWAY from the tag, change AIM_SIGN in ByteBanditsConstants.
            double error = AIM_SIGN * tx;
            aimPower = (error * KP_AIM) + (Math.signum(error) * MIN_AIM_POWER);
            aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
        }

        // Software rotation limits so the cables never wrap.
        if ((currentAngleDeg >= MAX_ANGLE_DEG && aimPower > 0) || (currentAngleDeg <= MIN_ANGLE_DEG && aimPower < 0)) {
            aimPower = 0.0;
        }
        // Rear magnet = the back of the travel. Never push further round; coming back is allowed.
        if (rearlimit.isTriggered() && Math.signum(aimPower) == Math.signum(currentAngleDeg)) {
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

    /** Drive to the target angle and hold it there using RUN_TO_POSITION, at MANUAL_POWER. */
    public void holdTargetAngle() {
        holdTargetAngle(MANUAL_POWER);
    }

    /** Same, but choose how fast the turret moves (0 to 1). Odometry aim uses ODO_AIM_POWER. */
    public void holdTargetAngle(double power) {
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
        motor.setPower(Math.abs(power));
    }

    // =====================================================================================
    // READING THE TURRET
    // =====================================================================================

    /** Where the turret points now, in degrees. Only meaningful once homed. */
    public double getCurrentAngleDeg() {
        return motor.getCurrentPosition() / TICKS_PER_DEGREE
                + HOME_ANGLE_DEG
                + TURRET_HOME_OFFSET_DEG;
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
        return frontlimit.isTriggered();
    }

    /** True while the turret is on the rear magnet (the back of its travel). */
    public boolean isRearLimitTriggered() {
        return rearlimit.isTriggered();
    }

    /** True while auto-aiming with the tag inside AIM_TOLERANCE. Use it to decide when to shoot. */
    public boolean isOnTarget() {
        return onTarget;
    }

    /**
     * True while holding a preset angle (not auto-aiming) and the turret has arrived within
     * HOLD_TOLERANCE_DEG of it. The preset-angle version of isOnTarget().
     */
    public boolean isAtTargetAngle() {
        return homed && !autoAiming
                && Math.abs(getCurrentAngleDeg() - targetAngleDeg) <= HOLD_TOLERANCE_DEG;
    }

    /** True if the turret is at a software limit or on the rear magnet, so the driver should turn the robot. */
    public boolean isAtLimit() {
        double angle = getCurrentAngleDeg();
        return angle >= MAX_ANGLE_DEG || angle <= MIN_ANGLE_DEG || rearlimit.isTriggered();
    }

    private int angleToTicks(double angleDeg) {
        return (int) Math.round(
                (angleDeg - HOME_ANGLE_DEG - TURRET_HOME_OFFSET_DEG)
                        * TICKS_PER_DEGREE
        );
    }

    /** Adds the turret's lines to the Driver Station. The OpMode still calls telemetry.update(). */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret Homed", homed);
        telemetry.addData("Front / Rear Magnet", "%s / %s",
                frontlimit.isTriggered() ? "ON" : "off", rearlimit.isTriggered() ? "ON" : "off");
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
