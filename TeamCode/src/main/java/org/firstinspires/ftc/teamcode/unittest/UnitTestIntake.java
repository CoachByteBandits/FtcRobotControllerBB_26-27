package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/**
 * Intake unit test.
 *
 *   Left joystick=on/off
 *   Right joystick=in/out
 *
 * WHAT TO CHECK
 *   1. A pulls a game piece IN. If it pushes out, flip the direction in IntakeSubsystem.
 *   2. The intake keeps running after you let go of A or B, and stops on X.
 */
@Disabled
@TeleOp(name = "Intake UT", group = "Unit Test")
public class UnitTestIntake extends LinearOpMode {

    boolean intakeDirection = true; //true = In false = Out
    boolean intakeStatus = false;   //false = stopped true = running

    @Override
    public void runOpMode() {
        // Build subsystems INSIDE runOpMode. hardwareMap is still null when the class is created.
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);

        telemetry.addLine("Intake UT ready.  A = in   B = out   X = stop");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad2.left_stick_button) {
                if(intakeStatus) {
                    intake.stop();
                }
                else {
                    intake.in();
                }
                intakeStatus = !intakeStatus;
            } else if (gamepad2.right_stick_button) {
                if(intakeDirection){
                    intake.out();
                }
                else{
                    intake.in();
                }
                intakeDirection = !intakeDirection;
            }

            telemetry.addLine("Right Click = in / Out   Left Click = start / stop");
            intake.addTelemetry(telemetry);
            telemetry.update();
        }

        intake.stop();
    }
}
