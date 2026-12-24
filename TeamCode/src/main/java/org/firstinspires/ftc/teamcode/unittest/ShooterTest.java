package org.firstinspires.ftc.teamcode.unittest;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
@TeleOp(name = "ShooterTest UT", group = "Unit Test")
public class ShooterTest extends LinearOpMode {
    ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);

    @Override
    public void runOpMode(){
        shooter.setTargetVelocity(1000);

        while (opModeIsActive()){
            shooter.update();
            if (gamepad1.b && !gamepad1.x){
                shooter.changeTargetVelocity(gamepad1.right_trigger * 10.0);
            }
            else if (gamepad1.x && !gamepad1.b) {
                shooter.setTargetVelocity(-gamepad1.left_trigger);
            }

        }
        shooter.addTelemetry(telemetry);
        telemetry.addData("Target Velocity", shooter.getTargetVelocity());
        telemetry.addData("Current Velocity", shooter.getVelocity());
        telemetry.addData("Current RPM", shooter.getRpm());
        telemetry.addData("Target RPM", shooter.getTargetRpm());
        telemetry.addData("Bang Bang Active?", shooter.isBangBangActive());
        telemetry.update();

    }
}
