
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Motors Test", group = "Test")
public class motorTest extends LinearOpMode {

    private DcMotorEx motor1;
    private DcMotorEx motor2;

    // SETTINGS
    private static final double MaxVel = 1300.0;

    // Change this to match your motor's maximum safe velocity
    private static final double Turbo = 2800.0;

    private static final double TriggerDeadzone = 0.05;

    @Override
    public void runOpMode() {

        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "motor2");

        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor1.setDirection(DcMotor.Direction.REVERSE);
        motor2.setDirection(DcMotor.Direction.FORWARD);

        double requestedVelocity = 0;

        telemetry.addLine("Single Motor Velocity Control");
        telemetry.addLine("Right Trigger: Increase");
        telemetry.addLine("Left Trigger: Decrease");
        telemetry.addLine("Hold RB: Disable speed limiter");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Read triggers
            double rightTrigger = gamepad1.right_trigger;
            double leftTrigger = gamepad1.left_trigger;

            // Calculate requested velocity
            requestedVelocity =
                    (rightTrigger - leftTrigger) * Turbo;

            // Check whether limiter is disabled
            boolean limiterDisabled = gamepad1.right_bumper;
            // Select velocity limit
            double velocityLimit = limiterDisabled
                    ? Turbo
                    : MaxVel;

            // Apply velocity limit
            requestedVelocity = Range.clip(
                    requestedVelocity,
                    -velocityLimit,
                    velocityLimit
            );

            // Stop small trigger inputs
            if (Math.abs(rightTrigger - leftTrigger)
                    < TriggerDeadzone) {
                requestedVelocity = 0;
            }

            // Set motor velocity
            motor1.setVelocity(requestedVelocity);
            motor2.setVelocity(requestedVelocity);

            // Telemetry
            telemetry.addData("Requested Velocity",
                    requestedVelocity);

            telemetry.addData("Actual Velocity MOTOR 1", motor1.getVelocity());
            telemetry.addData("Actual Velocity MOTOR 2", motor2.getVelocity());

            telemetry.addData("Speed Limiter",
                    limiterDisabled ? "DISABLED" : "ENABLED");

            telemetry.addData("Velocity Limit",
                    velocityLimit);

            telemetry.update();
        }

        motor1.setVelocity(0);
        motor2.setVelocity(0);
        motor1.setPower(0);
        motor2.setPower(0);
    }
}
