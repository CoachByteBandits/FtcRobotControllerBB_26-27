package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.testpackage;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.subsystems.LimelightSubsystem;

@TeleOp(name = "Limelight Vision Test")
public class LimelightTestOpMode extends LinearOpMode {

    private LimelightSubsystem vision;

    @Override
    public void runOpMode() {
        // Must match the device name in your Robot Controller configuration
        vision = new LimelightSubsystem(hardwareMap, "limelight");
        vision.start();

        waitForStart();

        while (opModeIsActive()) {
            // If using an IMU/Odometry heading, pass it here for MegaTag2:
            // double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            // vision.updateWithOrientation(headingDeg, 0);

            vision.update();

            if (vision.hasValidTarget()) {
                double horizontalError = vision.getTx();
                // Feed horizontalError into a PID loop for auto-aiming or auto-alignment
            }

            vision.sendTelemetry(telemetry);
            telemetry.update();
        }

        vision.stop();
    }
}