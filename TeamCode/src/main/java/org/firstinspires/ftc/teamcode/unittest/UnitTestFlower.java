package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem;

/**
 * Flower unit test.
 *
 *   dpad up = raise      dpad down = lower      X = stop
 *
 * DO THIS FIRST, BEFORE PRESSING START (nothing moves):
 *   Look at "Flower Limit Switch". Press the switch by hand.
 *   It must say NOT PRESSED when free and PRESSED when you press it.
 *   If it is backwards, change FLOWER_LIMIT_PRESSED_STATE in ByteBanditsConstants.
 *   (Backwards means raise() stops instantly and thinks it is already at the top.)
 *
 * THEN, AFTER START
 *   1. dpad up: flower moves UP and stops at the switch. "At Top" turns true.
 *      Moves down instead -> flip the sign of FLOWER_UP_POWER and FLOWER_DOWN_POWER.
 *   2. "Timed Out" stays false. True means it never reached the switch.
 *   3. dpad down: flower moves down for FLOWER_DOWN_TIME_SEC, then stops by itself.
 */
@Disabled
@TeleOp(name = "Flower UT", group = "Unit Test")
public class UnitTestFlower extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Build subsystems INSIDE runOpMode. hardwareMap is still null when the class is created.
        FlowerSubsystem flower = new FlowerSubsystem(hardwareMap);

        boolean prevUp = false;
        boolean prevDown = false;

        // Init loop: nothing moves, so the switch can be checked by hand.
        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("Flower UT ready. Press the limit switch by hand to check it.");
            flower.addTelemetry(telemetry);
            telemetry.update();
        }

        while (opModeIsActive()) {
            // One press = one move. raise()/lower() restart the timer every time they are called.
            if (gamepad1.dpad_up && !prevUp) {
                flower.raise();
            }
            if (gamepad1.dpad_down && !prevDown) {
                flower.lower();
            }
            if (gamepad1.x) {
                flower.stop();
            }
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;

            flower.update();    // every loop: this is what moves and stops the servos

            telemetry.addLine("dpad up = raise   dpad down = lower   X = stop");
            flower.addTelemetry(telemetry);
            telemetry.addData("At Top", flower.isAtTop());
            telemetry.addData("Timed Out", flower.hasTimedOut());
            telemetry.update();
        }

        flower.stop();
    }
}


