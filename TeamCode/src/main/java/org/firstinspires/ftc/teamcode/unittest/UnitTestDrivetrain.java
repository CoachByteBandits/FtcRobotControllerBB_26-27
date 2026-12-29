package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;

/**
 * Drivetrain unit test. PUT THE ROBOT ON BLOCKS for the wheel check.
 *
 * WHEEL CHECK (hold one D-pad direction; that ONE wheel should spin FORWARD):
 *   Left = front left     Up = front right
 *   Down = back left      Right = back right
 *
 * DRIVE CHECK (no D-pad held):
 *   left stick = forward / back and strafe      right stick = turn
 *   B = speed +20% (max 100%)                   X = speed -20% (min 0%)
 */
@Disabled
@TeleOp(name = "Drivetrain UT", group = "Unit Test")
public class UnitTestDrivetrain extends LinearOpMode {

    private static final double WHEEL_TEST_POWER = 0.3;

    @Override
    public void runOpMode() {
        DrivetrainSubsystem dt = new DrivetrainSubsystem(hardwareMap);

        int speedStep = 5;          // 0 to 5, each step is 20%
        boolean lastB = false;
        boolean lastX = false;

        telemetry.addLine("Drivetrain UT ready. Robot on blocks for the wheel check.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Change speed once per press, not every loop
            boolean b = gamepad1.b;
            boolean x = gamepad1.x;
            if (b && !lastB) speedStep = Math.min(5, speedStep + 1);
            if (x && !lastX) speedStep = Math.max(0, speedStep - 1);
            lastB = b;
            lastX = x;

            boolean left = gamepad1.dpad_left;
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean right = gamepad1.dpad_right;

            if (left || up || down || right) {
                dt.leftFrontDrive.setPower(left ? WHEEL_TEST_POWER : 0);
                dt.rightFrontDrive.setPower(up ? WHEEL_TEST_POWER : 0);
                dt.leftBackDrive.setPower(down ? WHEEL_TEST_POWER : 0);
                dt.rightBackDrive.setPower(right ? WHEEL_TEST_POWER : 0);

                telemetry.addLine("WHEEL CHECK");
            } else {
                double axial   = -gamepad1.left_stick_y;
                double lateral =  gamepad1.left_stick_x;
                double yaw     =  gamepad1.right_stick_x;

                // Limit the combined sticks to 1 first, then apply the speed setting.
                // This keeps every wheel at or below the chosen percentage.
                double max = Math.max(1.0, Math.abs(axial) + Math.abs(lateral) + Math.abs(yaw));
                double scale = (speedStep / 5.0) / max;

                dt.drive(axial * scale, lateral * scale, yaw * scale);

                telemetry.addLine("DRIVE CHECK  (hold D-pad for one wheel)");
                dt.addTelemetry(telemetry);
            }
            telemetry.addData("Speed", "%d%%", speedStep * 20);
            telemetry.update();
        }

        dt.stop();
    }
}