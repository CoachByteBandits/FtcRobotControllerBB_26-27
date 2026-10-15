package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "Limelight Auto")
public class UsingTagID extends LinearOpMode {
    private LimelightCamera limelightCamera;
    private DcMotor leftMotor;
    private DcMotor rightMotor;

    private final double Kp = 0.015;
    private final double TOLERANCE_DEGREES = 1.5;
    private final double MIN_TURNING_POWER = 0.05;
    private final double SEARCH_POWER = 0.4;
    private final double DRIVE_POWER = 0.5;
    private final double MAX_TURN_POWER = 0.7;
    private final double FAR_DISTANCE = 30.0;
    private final double CLOSE_DISTANCE = 25.0;

    //color approach
    private final double STOP_GAP_INCHES = 1.0;     // stop when this far from the object
    private final double COLOR_DRIVE_POWER = 0.3;

    @Override
    public void runOpMode() {
        limelightCamera = new LimelightCamera(hardwareMap);

        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        leftMotor.setDirection(DcMotor.Direction.FORWARD);
        rightMotor.setDirection(DcMotor.Direction.REVERSE);

        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        limelightCamera.start();

        waitForStart();

        while (opModeIsActive()) {

            limelightCamera.updateAll();

            // lock onto a color pipeline while chasing it, release when lost
            if (limelightCamera.seesAnyColor()) {
                limelightCamera.lockToActiveColor();
            } else {
                limelightCamera.unlock();
            }

            telemetry.addData("Tag ID", limelightCamera.getTagID());
            telemetry.addData("Visible Tags", limelightCamera.getVisibleTagIDs());
            telemetry.addData("Distance", limelightCamera.getDirectDistanceInches());
            telemetry.addData("Direction", limelightCamera.getDirection());
            telemetry.addData("Angle", limelightCamera.getDirectionDegrees());
            telemetry.addData("TX", limelightCamera.getTx());
            telemetry.addData("TY", limelightCamera.getTy());

            if (limelightCamera.seesAnyColor()) {
                //color>apriltag priority
                telemetry.addData("Detected", limelightCamera.getColorName());
                telemetry.addData("Color Distance (in)", "%.2f",
                        limelightCamera.getColorDistanceInches());
                approachColor();

            } else if (limelightCamera.seesBlueScoring()) {
                telemetry.addData("Alliance", "BLUE");
                telemetry.addData("Side", "SCORING");
                followTag();

            } else if (limelightCamera.seesRedScoring()) {
                telemetry.addData("Alliance", "RED");
                telemetry.addData("Side", "SCORING");
                followTag();

            } else if (limelightCamera.seesBlueAudience()) {
                telemetry.addData("Alliance", "BLUE");
                telemetry.addData("Side", "AUDIENCE");
                stopDrive();

            } else if (limelightCamera.seesRedAudience()) {
                telemetry.addData("Alliance", "RED");
                telemetry.addData("Side", "AUDIENCE");
                stopDrive();

            } else {
                telemetry.addData("Detected", "NONE");
                telemetry.addData("Alliance", "NONE");
                telemetry.addData("Side", "SEARCHING");
                searchForTag();
            }

            telemetry.update();
        }

        stopDrive();
        limelightCamera.stop();
    }

    private void approachColor() {

        double tx = limelightCamera.getColorTx();
        double ta = limelightCamera.getColorArea();

        if (ta > 15.0) {

            stopDrive();

            telemetry.addData(
                    "Approach",
                    "ARRIVED");

            return;
        }

        double turn = tx * 0.02;

        double leftPower = COLOR_DRIVE_POWER + turn;

        double rightPower = COLOR_DRIVE_POWER - turn;

        leftPower = Math.max(-0.7, Math.min(0.7, leftPower));

        rightPower = Math.max(-0.7, Math.min(0.7, rightPower));

        leftMotor.setPower(leftPower);
        rightMotor.setPower(rightPower);

        telemetry.addData("TX", tx);
        telemetry.addData("TA", ta);
    }

    private void followTag() {
        double tx = limelightCamera.getTx();
        double distance = limelightCamera.getDirectDistanceInches();
        double turnPower = 0.0;
        double drivePower = 0.0;

        if (Math.abs(tx) > TOLERANCE_DEGREES) {
            turnPower = tx * Kp;

            if (turnPower > 0) {
                turnPower += MIN_TURNING_POWER;
            } else if (turnPower < 0) {
                turnPower -= MIN_TURNING_POWER;
            }

            turnPower = Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, turnPower));
        }

        if (distance > FAR_DISTANCE) {
            drivePower = DRIVE_POWER;
        } else if (distance < CLOSE_DISTANCE) {
            drivePower = -DRIVE_POWER;
        }

        double leftPower = drivePower + turnPower;
        double rightPower = drivePower - turnPower;

        double maxPower = Math.max(Math.abs(leftPower), Math.abs(rightPower));

        if (maxPower > 1.0) {
            leftPower /= maxPower;
            rightPower /= maxPower;
        }

        leftMotor.setPower(leftPower);
        rightMotor.setPower(rightPower);

        telemetry.addData("Turn Power", "%.3f", turnPower);
        telemetry.addData("Drive Power", "%.3f", drivePower);
        telemetry.addData("Left Power", "%.3f", leftPower);
        telemetry.addData("Right Power", "%.3f", rightPower);

        telemetry.addData("\n\n--DEBUG VARIABLES--", "\n");

        telemetry.addData("Blue", limelightCamera.seesBlue());
        telemetry.addData("Yellow", limelightCamera.seesYellow());
        telemetry.addData("Red", limelightCamera.seesRed());
        telemetry.addData("Color TX", limelightCamera.getColorTx());
        telemetry.addData("Color Area", limelightCamera.getColorArea());
        telemetry.addData("Color", limelightCamera.getColorName());
    }

    private void searchForTag() {
        leftMotor.setPower(SEARCH_POWER);
        rightMotor.setPower(-SEARCH_POWER);
    }

    private void stopDrive() {
        leftMotor.setPower(0);
        rightMotor.setPower(0);
    }
}