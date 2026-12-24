package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;

@TeleOp(name = "Drivetrain UT", group = "Unit Test")
public class UnitTestDrivetrain extends LinearOpMode {
    DrivetrainSubsystem dt = new DrivetrainSubsystem(hardwareMap);

    @Override
    public void runOpMode() {
        while (opModeIsActive()) {
            dt.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
            dt.addTelemetry(telemetry);
            telemetry.update();
        }
    }


}
