package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "LED Light Controller")
public class LEDLightController extends LinearOpMode {

    private Servo ledControl;

    @Override
    public void runOpMode() {

        ledControl = hardwareMap.get(Servo.class, "ledControl");

        // Initial RC channel position
        ledControl.setPosition(0.0);

        waitForStart();

        while (opModeIsActive()) {

            // A: Short toggle to change lighting mode
            if (gamepad1.a) {
                ledControl.setPosition(1.0);
                sleep(200);

                ledControl.setPosition(0.0);
                sleep(200);

                while (gamepad1.a && opModeIsActive()) {
                    idle();
                }
            }

            // B: Long toggle to turn lights ON/OFF
            if (gamepad1.b) {
                ledControl.setPosition(1.0);
                sleep(1200);

                ledControl.setPosition(0.0);
                sleep(200);

                while (gamepad1.b && opModeIsActive()) {
                    idle();
                }
            }

            telemetry.addData("LED Control", "Active");
            telemetry.addData("Mode Button", "A");
            telemetry.addData("Power Button", "B");
            telemetry.update();

        }
    }
}