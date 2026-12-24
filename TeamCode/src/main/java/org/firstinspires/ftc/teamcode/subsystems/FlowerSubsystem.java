package org.firstinspires.ftc.teamcode.subsystems;


import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The flower transfer: two continuous servos and the limit switch at the top.
 *
 *   flower.raise();     // start moving up; stops by itself at the limit switch (or on timeout)
 *   flower.lower();     // start moving down; stops by itself after FLOWER_DOWN_TIME_SEC
 *   flower.update();    // call EVERY loop, including the init loop, so it can stop itself
 *
 * Homing during init is just raise() followed by update() in the init loop.
 *
 * Robot configuration names: "leftFlower", "rightFlower", "flowerLimit".
 */
public class FlowerSubsystem {

    public enum State { IDLE, GOING_UP, GOING_DOWN }

    private final CRServo left;
    private final CRServo right;
    private final DigitalChannel limit;
    private final ElapsedTime timer = new ElapsedTime();

    private State state = State.IDLE;
    private boolean atTop = false;
    private boolean timedOut = false;

    public FlowerSubsystem(HardwareMap hardwareMap) {
        left  = hardwareMap.get(CRServo.class, "leftFlower");
        right = hardwareMap.get(CRServo.class, "rightFlower");
        limit = hardwareMap.get(DigitalChannel.class, "flowerLimit");

        left.setDirection(DcMotorSimple.Direction.REVERSE);
        right.setDirection(DcMotorSimple.Direction.FORWARD);
        limit.setMode(DigitalChannel.Mode.INPUT);

        setPower(0.0);
    }

    /** Start moving up. */
    public void raise() {
        atTop = false;
        timedOut = false;
        state = State.GOING_UP;
        timer.reset();
    }

    /** Start moving down. */
    public void lower() {
        atTop = false;
        timedOut = false;
        state = State.GOING_DOWN;
        timer.reset();
    }

    /** Runs the servos for the current state and stops them when the move is finished. */
    public void update() {
        switch (state) {

            case GOING_UP:
                if (isLimitPressed()) {
                    setPower(0.0);
                    atTop = true;
                    timedOut = false;
                    state = State.IDLE;

                } else if (timer.seconds() >= FLOWER_UP_TIMEOUT_SEC) {
                    setPower(0.0);
                    timedOut = true;
                    state = State.IDLE;

                } else {
                    setPower(FLOWER_UP_POWER);
                }
                break;

            case GOING_DOWN:
                if (timer.seconds() >= FLOWER_DOWN_TIME_SEC) {
                    setPower(0.0);
                    state = State.IDLE;
                } else {
                    setPower(FLOWER_DOWN_POWER);
                }
                break;

            case IDLE:
            default:
                setPower(0.0);
                break;
        }
    }

    /** Stop where it is and cancel any move in progress. */
    public void stop() {
        state = State.IDLE;
        setPower(0.0);
    }

    private void setPower(double power) {
        left.setPower(power);
        right.setPower(power);
    }

    /** True while the top limit switch is pressed. */
    public boolean isLimitPressed() {
        return limit.getState();
    }

    /** True once a raise() has finished at the limit switch. */
    public boolean isAtTop() {
        return atTop;
    }

    /** True if the last raise() gave up before reaching the switch. */
    public boolean hasTimedOut() {
        return timedOut;
    }

    public State getState() {
        return state;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flower State", state);
        telemetry.addData("Flower Limit Switch", isLimitPressed() ? "PRESSED" : "NOT PRESSED");
        if (timedOut) {
            telemetry.addData("WARNING", "Check flower switch and direction");
        }
    }
}


