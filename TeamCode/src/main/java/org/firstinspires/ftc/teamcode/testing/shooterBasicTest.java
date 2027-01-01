package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter Basic Test")
public class shooterBasicTest extends LinearOpMode {

    private DcMotorEx shooter;
    private DcMotorEx flywheelBooster;

    private double targetVelocity = 1160;

    // Sequence timer
    private ElapsedTime sequenceTimer = new ElapsedTime();

    @Override
    public void runOpMode() {

        shooter = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheelBooster = hardwareMap.get(DcMotorEx.class, "flywheelBooster");

        // Shooter and intake configuration
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelBooster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelBooster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        flywheelBooster.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // Reset Pinpoint position and heading

        sleep(500);

        // Start timers
        sequenceTimer.reset();

        while (opModeIsActive()) {

            // Handle bumper buttons for continuous velocity adjustment
            boolean rightBumper = gamepad1.right_bumper;
            boolean leftBumper = gamepad1.left_bumper;

            // Right bumper held: increase speed by 20 each loop iteration
            if (rightBumper) {
                targetVelocity += 20;
            }
            // Left bumper held: decrease speed by 20 each loop iteration
            if (leftBumper) {
                targetVelocity -= 20;
            }

            // Apply target velocity to motors
            shooter.setVelocity(targetVelocity);
            flywheelBooster.setVelocity(targetVelocity);

            // Read each motor's current velocity before calculating its command.
            double shooterActualVelocity = shooter.getVelocity();
            double boosterActualVelocity = flywheelBooster.getVelocity();

            // Calculate errors using the actual measured velocities.
            double shooterError = targetVelocity - shooterActualVelocity;
            double boosterError = targetVelocity - boosterActualVelocity;
            double shooterErrorPercent = 0;
            double boosterErrorPercent = 0;

            if (targetVelocity != 0) {
                shooterErrorPercent = (shooterError / targetVelocity) * 100.0;
                boosterErrorPercent = (boosterError / targetVelocity) * 100.0;
            }

            // Telemetry
            telemetry.addLine("Shooter Velocity");
            telemetry.addData("Target Velocity", "%.1f", targetVelocity);
            telemetry.addData("Right Bumper", rightBumper);
            telemetry.addData("Left Bumper", leftBumper);
            telemetry.addData("Shooter Actual Velocity", "%.1f", shooterActualVelocity);
            telemetry.addData("Booster Actual Velocity", "%.1f", boosterActualVelocity);
            telemetry.addData("Shooter Velocity Error", "%.1f", shooterError);
            telemetry.addData("Booster Velocity Error", "%.1f", boosterError);
            telemetry.addData("Shooter Error Percent", "%.2f%%", shooterErrorPercent);
            telemetry.addData("Booster Error Percent", "%.2f%%", boosterErrorPercent);
            telemetry.update();

            sleep(150);
        }

        // Stop Motors When OpMode Ends
        shooter.setVelocity(0);
        shooter.setPower(0);
        flywheelBooster.setVelocity(0);
        flywheelBooster.setPower(0);
    }

    // Create wait function
    private void waitWithTelemetry(long durationMs) {

        long endTime = System.currentTimeMillis() + durationMs;

        while (opModeIsActive()
                && !isStopRequested()
                && System.currentTimeMillis() < endTime) {

            idle();
        }
    }
}