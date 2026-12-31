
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

public class TurretSubsystem {

    private final DcMotorEx motor;
    private final MagnetLimitSubsystem frontLimit;
    private final MagnetLimitSubsystem rearLimit;

    private double targetAngleDeg = 0.0;
    private double activeHomeOffsetDeg = TURRET_HOME_OFFSET_DIRECT_DEG;
    private boolean homed = false;

    private static final double ANGLE_TOLERANCE_DEG = 2.0;

    private enum AsyncHomeState {
        IDLE, LEFT, RIGHT, CORRECTING, DONE, FAILED
    }

    private AsyncHomeState asyncHomeState = AsyncHomeState.IDLE;
    private final ElapsedTime asyncHomeTimer = new ElapsedTime();
    private boolean approachedFromRear = false;

    public TurretSubsystem(HardwareMap hardwareMap) {
        this(
                hardwareMap,
                TURRETSPIN,
                TURRETFRONTLIMIT,
                TURRETREARLIMIT
        );
    }

    public TurretSubsystem(
            HardwareMap hardwareMap,
            String motorName,
            String frontLimitName,
            String rearLimitName
    ) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);

        frontLimit = new MagnetLimitSubsystem(hardwareMap, frontLimitName);
        rearLimit = new MagnetLimitSubsystem(hardwareMap, rearLimitName);

        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // --------------------------------------------------
    // BLOCKING HOMING FOR LINEAR OPMODES
    // --------------------------------------------------

    public boolean home(LinearOpMode opMode) {

        homed = false;
        targetAngleDeg = 0.0;
        approachedFromRear = false;

        ElapsedTime timer = new ElapsedTime();

        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (!frontLimit.isTriggered()) {

            // Search LEFT.
            timer.reset();

            while (
                    !opMode.isStopRequested()
                            && opMode.opModeInInit()
                            && !rearLimit.isTriggered()
                            && !frontLimit.isTriggered()
                            && timer.seconds() < HOMING_TIMEOUT
            ) {
                motor.setPower(-HOMING_POWER);
                opMode.idle();
            }

            motor.setPower(0);

            if (opMode.isStopRequested() || !opMode.opModeInInit()) {
                return failHoming();
            }

            if (frontLimit.isTriggered()) {
                approachedFromRear = false;

            } else {

                if (!rearLimit.isTriggered()) {
                    return failHoming();
                }

                approachedFromRear = true;

                // Search RIGHT until front magnet.
                timer.reset();

                while (
                        !opMode.isStopRequested()
                                && opMode.opModeInInit()
                                && !frontLimit.isTriggered()
                                && timer.seconds() < HOMING_TIMEOUT
                ) {
                    motor.setPower(HOMING_POWER);
                    opMode.idle();
                }

                motor.setPower(0);

                if (
                        opMode.isStopRequested()
                                || !opMode.opModeInInit()
                                || !frontLimit.isTriggered()
                ) {
                    return failHoming();
                }
            }
        }

        activeHomeOffsetDeg = approachedFromRear
                ? TURRET_HOME_OFFSET_FROM_REAR_DEG
                : TURRET_HOME_OFFSET_DIRECT_DEG;

        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        int correctedTarget = angleToTicks(0.0);

        motor.setTargetPosition(correctedTarget);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(MANUAL_POWER);

        timer.reset();

        while (
                !opMode.isStopRequested()
                        && opMode.opModeInInit()
                        && motor.isBusy()
                        && timer.seconds() < HOMING_TIMEOUT
        ) {
            opMode.idle();
        }

        if (
                opMode.isStopRequested()
                        || !opMode.opModeInInit()
                        || motor.isBusy()
        ) {
            return failHoming();
        }

        targetAngleDeg = 0.0;
        homed = true;

        motor.setTargetPosition(correctedTarget);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(MANUAL_POWER);

        return true;
    }

    // --------------------------------------------------
    // NON-BLOCKING HOMING FOR ITERATIVE OPMODES
    // --------------------------------------------------

    public void startHoming() {

        homed = false;
        targetAngleDeg = 0.0;
        approachedFromRear = false;

        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        asyncHomeTimer.reset();

        if (frontLimit.isTriggered()) {
            activeHomeOffsetDeg = TURRET_HOME_OFFSET_DIRECT_DEG;
            beginCorrection();
        } else {
            asyncHomeState = AsyncHomeState.LEFT;
        }
    }

    public void updateHoming() {

        if (
                asyncHomeState == AsyncHomeState.IDLE
                        || asyncHomeState == AsyncHomeState.DONE
                        || asyncHomeState == AsyncHomeState.FAILED
        ) {
            return;
        }

        if (asyncHomeTimer.seconds() >= HOMING_TIMEOUT) {
            failAsyncHoming();
            return;
        }

        boolean front = frontLimit.isTriggered();
        boolean rear = rearLimit.isTriggered();

        switch (asyncHomeState) {

            case LEFT:

                if (front) {
                    approachedFromRear = false;
                    activeHomeOffsetDeg = TURRET_HOME_OFFSET_DIRECT_DEG;
                    beginCorrection();

                } else if (rear) {
                    motor.setPower(0);

                    approachedFromRear = true;
                    asyncHomeTimer.reset();
                    asyncHomeState = AsyncHomeState.RIGHT;

                } else {
                    motor.setPower(-HOMING_POWER);
                }

                break;

            case RIGHT:

                if (front) {
                    activeHomeOffsetDeg = TURRET_HOME_OFFSET_FROM_REAR_DEG;
                    beginCorrection();

                } else {
                    motor.setPower(HOMING_POWER);
                }

                break;

            case CORRECTING:

                if (!motor.isBusy()) {
                    motor.setPower(0);
                    targetAngleDeg = 0.0;
                    homed = true;
                    asyncHomeState = AsyncHomeState.DONE;

                } else {
                    motor.setPower(MANUAL_POWER);
                }

                break;

            default:
                break;
        }
    }

    private void beginCorrection() {

        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        int correctedTarget = angleToTicks(0.0);

        motor.setTargetPosition(correctedTarget);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(MANUAL_POWER);

        asyncHomeTimer.reset();
        asyncHomeState = AsyncHomeState.CORRECTING;
    }

    private void failAsyncHoming() {
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        homed = false;
        asyncHomeState = AsyncHomeState.FAILED;
    }

    public boolean isHomingFinished() {
        return asyncHomeState == AsyncHomeState.DONE
                || asyncHomeState == AsyncHomeState.FAILED;
    }

    public String getHomingStatus() {
        return asyncHomeState.toString();
    }

    private boolean failHoming() {
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        homed = false;
        return false;
    }

    // --------------------------------------------------
    // ENCODER / ANGLE CONVERSION
    // --------------------------------------------------

    public int getCurrentTicks() {
        return motor.getCurrentPosition();
    }

    public double getCurrentAngleDeg() {
        return motor.getCurrentPosition() / TICKS_PER_DEGREE
                + HOME_ANGLE_DEG
                + activeHomeOffsetDeg;
    }

    public int angleToTicks(double angleDeg) {
        return (int) Math.round(
                (angleDeg - HOME_ANGLE_DEG - activeHomeOffsetDeg)
                        * TICKS_PER_DEGREE
        );
    }

    public double getActiveHomeOffsetDeg() {
        return activeHomeOffsetDeg;
    }

    // --------------------------------------------------
    // TARGET CONTROL
    // --------------------------------------------------

    public void setTargetAngle(double angleDeg) {
        targetAngleDeg = Range.clip(
                angleDeg,
                MIN_ANGLE_DEG,
                MAX_ANGLE_DEG
        );
    }

    public void nudge(double degrees) {
        setTargetAngle(targetAngleDeg + degrees);
    }

    public void holdTargetAngle() {
        holdTargetAngle(targetAngleDeg);
    }

    public void holdTargetAngle(double angleDeg) {

        if (!homed) {
            motor.setPower(0);
            return;
        }

        targetAngleDeg = Range.clip(
                angleDeg,
                MIN_ANGLE_DEG,
                MAX_ANGLE_DEG
        );

        motor.setTargetPosition(angleToTicks(targetAngleDeg));
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(MANUAL_POWER);
    }

    // --------------------------------------------------
    // MANUAL / AUTO AIM
    // --------------------------------------------------

    public void autoAim(boolean enabled, double aimPower) {

        if (!homed || !enabled) {
            motor.setPower(0);
            return;
        }

        aimPower = Range.clip(aimPower, -1.0, 1.0);

        if (frontLimit.isTriggered() && aimPower > 0) {
            aimPower = 0;
        }

        if (rearLimit.isTriggered() && aimPower < 0) {
            aimPower = 0;
        }

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(aimPower);
    }

    // --------------------------------------------------
    // STATUS
    // --------------------------------------------------

    public double getTargetAngleDeg() {
        return targetAngleDeg;
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean isMagnetTriggered() {
        return frontLimit.isTriggered();
    }

    public boolean isRearLimitTriggered() {
        return rearLimit.isTriggered();
    }

    public boolean isOnTarget() {
        return Math.abs(getCurrentAngleDeg() - targetAngleDeg)
                <= ANGLE_TOLERANCE_DEG;
    }

    public boolean isAtTargetAngle() {
        return isOnTarget();
    }

    public boolean isAtLimit() {
        return frontLimit.isTriggered() || rearLimit.isTriggered();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret Homed", homed);
        telemetry.addData("Turret Angle", getCurrentAngleDeg());
        telemetry.addData("Turret Target", targetAngleDeg);
        telemetry.addData("Turret Encoder", getCurrentTicks());
        telemetry.addData("Turret Home Offset", activeHomeOffsetDeg);
        telemetry.addData("Front Magnet", frontLimit.isTriggered());
        telemetry.addData("Rear Magnet", rearLimit.isTriggered());
    }

    public void stop() {
        motor.setPower(0);
    }

    public DcMotorEx getMotor() {
        return motor;
    }
}
