package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@TeleOp(name = "TurretTest UT", group = "Unit Test")
public class TurretTest extends LinearOpMode {

    private TurretSubsystem turret;

    @Override
    public void runOpMode() {

        turret = new TurretSubsystem(hardwareMap);

        telemetry.addLine("Turret Test Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            //Press guide button to home
            if (gamepad1.guide) {
                telemetry.addLine("Homing turret...");
                telemetry.update();

                turret.home(this);
            }

            //right and left bumper to move
            double manualPower = gamepad1.right_stick_x;
            if (turret.isHomed()) {

                if (gamepad1.right_bumper) {
                    turret.nudge(5);
                }
                if (gamepad1.left_bumper) {
                    turret.nudge(-5);
                }
                turret.holdTargetAngle();
            } else {
                turret.stop();
            }

            turret.addTelemetry(telemetry);
            telemetry.addData("Manual Power", "%.2f", manualPower);
            telemetry.update();
        }

        turret.stop();
    }
}