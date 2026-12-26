package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/**
 * Intake unit test.
 *
 *   A = in      B = out      X = stop
 *
 * WHAT TO CHECK
 *   1. A pulls a game piece IN. If it pushes out, flip the direction in IntakeSubsystem.
 *   2. The intake keeps running after you let go of A or B, and stops on X.
 */
@TeleOp(name = "Intake UT", group = "Unit Test")
public class UnitTestIntake extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Build subsystems INSIDE runOpMode. hardwareMap is still null when the class is created.
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);

        telemetry.addLine("Intake UT ready.  A = in   B = out   X = stop");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                intake.in();
            } else if (gamepad1.b) {
                intake.out();
            } else if (gamepad1.x) {
                intake.stop();
            }

            telemetry.addLine("A = in   B = out   X = stop");
            intake.addTelemetry(telemetry);
            telemetry.update();
        }

        intake.stop();
    }
}


