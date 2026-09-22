package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.DemoRobotCode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name="The Drive and Shoot")
public class HoodedShooter extends LinearOpMode {

    private CRServo leftFlywheel;
    private CRServo rightFlywheel;
    private DcMotor centerWheel;
    private DcMotor rightMotor;
    private DcMotor leftMotor;

    @Override
    public void runOpMode() {

        leftFlywheel = hardwareMap.get(CRServo.class, "leftFlywheel");
        rightFlywheel = hardwareMap.get(CRServo.class, "rightFlywheel");
        centerWheel = hardwareMap.get(DcMotor.class, "centerWheel");
        leftMotor=hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor=hardwareMap.get(DcMotor.class, "rightMotor");

        rightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        waitForStart();

        while(opModeIsActive()) {

            double drive = -gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;

            double leftPower = drive + turn;
            double rightPower = drive-turn;

            double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));

            if (max > 1.0) {
                leftPower /= max;
                rightPower /= max;
            }
            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);


            if(gamepad1.a){
                leftFlywheel.setPower(1.0);
                rightFlywheel.setPower(-1.0);
                sleep(1000);
                leftFlywheel.setPower(0.0);
                rightFlywheel.setPower(0.0);
            }
            if(gamepad1.right_trigger_pressed){
                centerWheel.setPower(1.0);
            }
            else{
                centerWheel.setPower((0.0));
            }


            if(gamepad1.b){
                leftFlywheel.setPower(0.0);
                rightFlywheel.setPower(0.0);
            }

            telemetry.addData("Center Wheel Power: ", centerWheel.getPower());
            telemetry.update();
        }
    }
}