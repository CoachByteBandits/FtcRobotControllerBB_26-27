package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.AutoTurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;

@TeleOp(name = "AutoTurretTest", group = "Test")
public class AutoTurretTest extends OpMode {

    private LimelightSubsystem limelight;

    private AutoTurretSubsystem turret = new AutoTurretSubsystem();
    private static final int TARGET_TAG_ID = 44;

    @Override
    public void init() {
        limelight = new LimelightSubsystem(hardwareMap, "limelight");
        limelight.setPipeline(LimelightSubsystem.PIPELINE_APRILTAG);
        turret.init(hardwareMap);

        telemetry.addLine("Starting all mechanisms");
    }

    @Override
    public void loop() {

        limelight.update();
        LLResultTypes.FiducialResult result = limelight.getTagById(TARGET_TAG_ID);

        if (result != null){
            telemetry.addData("curID", result.getFiducialId());
            telemetry.addData("bearing", "%.2f", -result.getTargetXDegrees());
        }
        else{
            telemetry.addLine("No Tag Found. Stopping Turret Rotation");
        }
        limelight.sendTelemetry(telemetry);
        telemetry.update();

        turret.update(result);
    }

    @Override
    public void start() {
        limelight.start();
        turret.resetTimer();
    }

    @Override
    public void stop() {
        limelight.stop();
    }


    private void toDetection(LLResultTypes.FiducialResult tag) {
        double bearing = -tag.getTargetXDegrees();

        AprilTagPoseFtc pose = new AprilTagPoseFtc(0, 0, 0, 0, 0, 0, 0, bearing,0);

    }
}