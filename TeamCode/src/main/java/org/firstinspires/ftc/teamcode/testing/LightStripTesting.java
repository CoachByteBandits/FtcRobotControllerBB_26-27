package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;

@Disabled
@TeleOp(name = "Light Strip Testing", group = "Test")
public class LightStripTesting extends LinearOpMode {

    private Servo light;

    private double lightPosition = 0.5;

    private final double STEP = 0.01;

    @Override
    public void runOpMode() {

        light = hardwareMap.get(Servo.class, "lightStrip");

        telemetry.addLine("Light Strip Testing");
        telemetry.addLine("Y = Next position");
        telemetry.addLine("A = Previous position");
        telemetry.addLine("X = Disable PWM");
        telemetry.addLine("B = Enable PWM");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.yWasPressed()) {
                lightPosition += STEP;
            }

            if (gamepad1.aWasPressed()) {
                lightPosition -= STEP;
            }

            // Keep position within servo limits
            lightPosition = Math.max(0.0,
                    Math.min(1.0, lightPosition));

            light.setPosition(lightPosition);

            if (gamepad1.xWasPressed()) {
                light.getController().pwmDisable();
            }

            if (gamepad1.bWasPressed()) {
                light.getController().pwmEnable();
            }

            telemetry.addData("Light Position", lightPosition);
            telemetry.addData("PWM Enabled", light.getController().getPwmStatus());

            telemetry.update();

            sleep(20);
        }
    }
}
