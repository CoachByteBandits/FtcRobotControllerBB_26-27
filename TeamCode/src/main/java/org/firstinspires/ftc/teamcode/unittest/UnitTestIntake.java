package org.firstinspires.ftc.teamcode.unittest;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
@TeleOp(name = "Intake UT", group = "Unit Test")
public class UnitTestIntake extends LinearOpMode {
    IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);

    @Override
    public void runOpMode(){
        while (opModeIsActive()){
            if (gamepad2.a) {
                intake.in();
            }


            if(gamepad2.b){
                intake.out();
            }

            intake.addTelemetry(telemetry);
            telemetry.update();
        }
    }
}
