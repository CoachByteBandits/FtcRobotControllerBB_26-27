package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;

import java.util.List;

@TeleOp(name = "Limelight Vision Test", group = "Test")
public class LimelightTestOpMode extends LinearOpMode {

    private LimelightSubsystem vision;

    private List<LLResultTypes.FiducialResult> LLTagList;
    //private LLResult resultll;

    private Servo rgbCAM = null;
    static final double CYAN = 0.56;
    static final double GREEN = 0.50;
    static final double RED = 0.277;    // goBILDA RGB indicator red
    static final double YELLOW = 0.388; // goBILDA RGB indicator yellow
    static final double BLANK = 0.00;




    @Override
    public void runOpMode() {
        // Must match the device name in your Robot Controller configuration
        vision = new LimelightSubsystem(hardwareMap, "limelight");
        rgbCAM = hardwareMap.get(Servo.class, "rgbCAM");
        vision.start();

        waitForStart();

        while (opModeIsActive()) {
            // If using an IMU/Odometry heading, pass it here for MegaTag2:
            // double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            // vision.updateWithOrientation(headingDeg, 0);

            vision.update();

            if (vision.hasValidTarget()) {
                LLTagList = vision.getFiducialResults();
                for (LLResultTypes.FiducialResult fiducialResult : LLTagList){
                    int id= fiducialResult.getFiducialId();

                    if (id >= 30 && id <= 37){
                        rgbCAM.setPosition(RED);
                    } else if (id >= 38 && id<= 45) {
                        rgbCAM.setPosition(CYAN);
                    }
                    else {
                        rgbCAM.setPosition(BLANK);
                    }
                }
                double horizontalError = vision.getTx();
                // Feed horizontalError into a PID loop for auto-aiming or auto-alignment
            }
            else{
                rgbCAM.setPosition(BLANK);
            }

            vision.sendTelemetry(telemetry);
            telemetry.update();
        }

        vision.stop();
    }
}