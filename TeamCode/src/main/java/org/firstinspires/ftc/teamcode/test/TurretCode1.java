package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;


@TeleOp(name = "TurretCode1", group = "Test")
public class TurretCode1 extends LinearOpMode {
    private DcMotor turretTurn;
    private DcMotor turretFlywheel;


        @Override
    public void runOpMode(){
        turretFlywheel = hardwareMap.get(DcMotor.class, "TurretFW");
        turretTurn = hardwareMap.get(DcMotor.class, "TurretTurn");

        waitForStart();

        while (opModeIsActive()) {

            double fwPower = gamepad1.right_trigger;
            double turn = gamepad1.left_stick_x;


            if (gamepad1.right_bumper) {
                turretFlywheel.setPower(fwPower);
            }
            else{
                turretFlywheel.setPower(0.0);
            }

            turretTurn.setPower(turn);


        }

    }
}
