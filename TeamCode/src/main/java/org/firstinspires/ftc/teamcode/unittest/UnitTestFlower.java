package org.firstinspires.ftc.teamcode.unittest;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

@TeleOp(name = "Flower UT", group = "Unit Test")
public class UnitTestFlower extends LinearOpMode {
    FlowerSubsystem flower = new FlowerSubsystem(hardwareMap);

    @Override
    public void runOpMode() {
        flower.raise();

        while (opModeIsActive()) {
            if(gamepad1.dpad_up){
                flower.raise();
            }

            if(gamepad1.dpad_down){
                flower.lower();
            }

        }
    }
}
