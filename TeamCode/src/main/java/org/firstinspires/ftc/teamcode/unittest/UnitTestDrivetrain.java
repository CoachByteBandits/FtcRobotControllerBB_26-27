package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;

/**
 * Drivetrain unit test. PUT THE ROBOT ON BLOCKS for the wheel check.
 *
 * WHEEL CHECK (hold one button; that ONE wheel should spin FORWARD):
 *   X = front left     Y = front right
 *   A = back left      B = back right
 *   Wrong wheel spins     -> motor is plugged into the wrong port or named wrong.
 *   Spins backward        -> flip that motor's direction in DrivetrainSubsystem.
 *
 * DRIVE CHECK (no button held):
 *   left stick = forward / back and strafe      right stick = turn
 *   Stick forward -> robot forward. Stick right -> robot slides right. Right stick right -> turns right.
 */
@TeleOp(name = "Drivetrain UT", group = "Unit Test")
public class UnitTestDrivetrain extends LinearOpMode {

    private static final double WHEEL_TEST_POWER = 0.3;

    @Override
    public void runOpMode() {
        // Build subsystems INSIDE runOpMode. hardwareMap is still null when the class is created.
        DrivetrainSubsystem dt = new DrivetrainSubsystem(hardwareMap);

        telemetry.addLine("Drivetrain UT ready. Robot on blocks for the wheel check.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean wheelCheck = gamepad1.x || gamepad1.y || gamepad1.a || gamepad1.b;

            if (wheelCheck) {
                dt.leftFrontDrive.setPower(gamepad1.x ? WHEEL_TEST_POWER : 0);
                dt.rightFrontDrive.setPower(gamepad1.y ? WHEEL_TEST_POWER : 0);
                dt.leftBackDrive.setPower(gamepad1.a ? WHEEL_TEST_POWER : 0);
                dt.rightBackDrive.setPower(gamepad1.b ? WHEEL_TEST_POWER : 0);

                telemetry.addLine("WHEEL CHECK");
                telemetry.addData("Spinning", gamepad1.x ? "FRONT LEFT" : gamepad1.y ? "FRONT RIGHT"
                                                                          : gamepad1.a ? "BACK LEFT" : "BACK RIGHT");
            } else {
                dt.driveWithGamepad(gamepad1);

                telemetry.addLine("DRIVE CHECK  (hold X / Y / A / B for one wheel)");
                dt.addTelemetry(telemetry);
            }
            telemetry.update();
        }

        dt.stop();
    }
}


