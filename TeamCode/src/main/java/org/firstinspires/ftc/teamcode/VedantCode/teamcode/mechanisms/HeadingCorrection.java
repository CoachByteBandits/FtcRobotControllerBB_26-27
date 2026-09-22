package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@Autonomous(name = "HeadingCorrection")
public class HeadingCorrection extends LinearOpMode {

    private DcMotor leftMotor;
    private DcMotor rightMotor;
    private IMU imu;
    private DistanceSensor distanceSensor;


    static final double COUNTS_PER_MOTOR_REV = 537.7;
    static final double WHEEL_DIAMETER_INCHES = 3.78;
        static final double COUNTS_PER_INCH =
            COUNTS_PER_MOTOR_REV /
                    (WHEEL_DIAMETER_INCHES * Math.PI);
    static final double KP_DRIVE = 0.02;
    static final double KP_TURN = 0.01;

    @Override
    public void runOpMode() {
        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        distanceSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");
        imu = hardwareMap.get(IMU.class, "imu");

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                ));

        imu.initialize(parameters);
        imu.resetYaw();

        waitForStart();

        if (opModeIsActive()) {
            driveForward(36, 0);
            turnToHeading(-90);
            driveForward(72, -90);
            turnToHeading(0);
            driveToWall(12, 0);
            stopRobot();
        }
    }
    private double getHeading() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.DEGREES);
    }
    private void driveForward(double inches, double targetHeading) {

        int moveCounts = (int)(inches * COUNTS_PER_INCH);
        int leftTarget = leftMotor.getCurrentPosition() + moveCounts;
        int rightTarget = rightMotor.getCurrentPosition() + moveCounts;

        leftMotor.setTargetPosition(leftTarget);
        rightMotor.setTargetPosition(rightTarget);
        leftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        double basePower = 0.5;

        while (opModeIsActive() &&
                leftMotor.isBusy() &&
                rightMotor.isBusy()) {

            double currentHeading = getHeading();
            double error = targetHeading - currentHeading;
            double correction = error * KP_DRIVE;
            double leftPower = basePower + correction;
            double rightPower = basePower - correction;

            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);

            telemetry.addData("Target Heading", targetHeading);
            telemetry.addData("Current Heading", currentHeading);
            telemetry.addData("Error", error);
            telemetry.update();
        }

        stopRobot();

        leftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
    private void turnToHeading(double targetHeading) {

        double error = targetHeading - getHeading();

        while (opModeIsActive() && Math.abs(error) > 2) {

            double currentHeading = getHeading();
            error = targetHeading - currentHeading;
            double turnPower = error * KP_TURN;

            if (Math.abs(turnPower) < 0.2) {
                turnPower = Math.signum(turnPower) * 0.2;
            }

            leftMotor.setPower(turnPower);
            rightMotor.setPower(-turnPower);

            telemetry.addData("Target", targetHeading);
            telemetry.addData("Heading",currentHeading);
            telemetry.addData("Error", error);
            telemetry.update();
        }

        stopRobot();
    }
    private void driveToWall(double stopDistance, double targetHeading) {

        double basePower = 0.4;

        while (opModeIsActive() && distanceSensor.getDistance(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH) > stopDistance) {

            double currentHeading = getHeading();
            double error = targetHeading - currentHeading;
            double correction = error * KP_DRIVE;
            double leftPower = basePower + correction;
            double rightPower = basePower - correction;

            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);

            telemetry.addData("Distance", distanceSensor.getDistance( org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH));
            telemetry.update();
        }

        stopRobot();
    }
    private void stopRobot() {

        leftMotor.setPower(0);
        rightMotor.setPower(0);
    }
}