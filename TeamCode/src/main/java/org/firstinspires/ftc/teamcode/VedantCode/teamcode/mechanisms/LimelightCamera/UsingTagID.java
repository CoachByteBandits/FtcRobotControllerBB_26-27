package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;


@Autonomous(name = "BIOBUZZ Limelight Test")
public class UsingTagID extends LinearOpMode {

    private LimelightCamera limelightCamera;

    private DcMotor leftMotor;
    private DcMotor rightMotor;


    private static final int BLUE_HIVE_SHOOTING_TAG = -100;
    private static final int RED_HIVE_SHOOTING_TAG = -101;


    @Override
    public void runOpMode() {

        limelightCamera = new LimelightCamera(hardwareMap);


        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class,"rightMotor");

        leftMotor.setDirection(DcMotor.Direction.FORWARD);
        rightMotor.setDirection(DcMotor.Direction.REVERSE);

        limelightCamera.start();

        waitForStart();


        while (opModeIsActive()) {

            limelightCamera.update();


            telemetry.addData("Tag ID", limelightCamera.getTagID());


            telemetry.addData("Distance", limelightCamera.getDirectDistanceInches());


            telemetry.addData("Direction", limelightCamera.getDirection());


            telemetry.addData("Angle", limelightCamera.getDirectionDegrees());


            telemetry.addData("TX", limelightCamera.getTx());


            telemetry.addData("TY", limelightCamera.getTy());


//color detection

            if (limelightCamera.seesYellow()) {

                telemetry.addData("Detected Color", "YELLOW");

                // YELLOW FILLER CODE
            }

            else if (limelightCamera.seesRed()) {

                telemetry.addData(
                        "Detected Color",
                        "RED"
                );

                // RED FILLER CODE

            }

            else if (limelightCamera.seesBlue()) {

                telemetry.addData(
                        "Detected Color",
                        "BLUE"
                );

                //BLUE FILLER CODE

            }

            else {

                telemetry.addData("Detected Color", "NONE");
            }


//Shooting

            if (limelightCamera.seesTag(BLUE_HIVE_SHOOTING_TAG)) {
                telemetry.addLine("BLUE HIVE shooting tag");

                spinRobot();
            }

            else if (limelightCamera.seesTag(RED_HIVE_SHOOTING_TAG)) {

                telemetry.addLine("RED HIVE shooting tag");

                spinRobot();
            }

            else {

                stopDrive();
            }


            telemetry.update();
        }



        stopDrive();
        limelightCamera.stop();
    }


    private void spinRobot() {

        leftMotor.setPower(1.0);
        rightMotor.setPower(-1.0);


        sleep(1000);


        stopDrive();
    }

    private void stopDrive() {

        leftMotor.setPower(0);
        rightMotor.setPower(0);
    }
}