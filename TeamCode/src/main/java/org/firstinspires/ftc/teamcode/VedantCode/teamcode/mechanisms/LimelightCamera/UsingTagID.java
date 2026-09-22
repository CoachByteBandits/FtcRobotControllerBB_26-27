package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "Using Tag ID", group = "Test")
public class UsingTagID extends LinearOpMode {

    private LimelightCamera limelightCamera;

    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;

    @Override
    public void runOpMode() {

        limelightCamera = new LimelightCamera(hardwareMap);

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        leftFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.FORWARD);
        rightFront.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.REVERSE);

        limelightCamera.start();

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            limelightCamera.update();

            telemetry.addData("Tag", limelightCamera.getTagID());
            telemetry.addData("Distance", limelightCamera.getDirectDistanceInches());
            telemetry.addData("Direction", limelightCamera.getDirection());
            telemetry.addData("Angle", limelightCamera.getDirectionDegrees());

            if (limelightCamera.seesTag(11)) {

                rightFront.setPower(1.0);
                rightBack.setPower(1.0);
                leftFront.setPower(1.0);
                leftBack.setPower(1.0);

                sleep(1000);

                rightFront.setPower(-1.0);
                rightBack.setPower(-1.0);
                leftFront.setPower(-1.0);
                leftBack.setPower(-1.0);

                sleep(1000);

                rightFront.setPower(0);
                rightBack.setPower(0);
                leftFront.setPower(0);
                leftBack.setPower(0);

            } else {

                rightFront.setPower(0);
                rightBack.setPower(0);
                leftFront.setPower(0);
                leftBack.setPower(0);
            }

            telemetry.update();
        }

        limelightCamera.stop();
    }
}