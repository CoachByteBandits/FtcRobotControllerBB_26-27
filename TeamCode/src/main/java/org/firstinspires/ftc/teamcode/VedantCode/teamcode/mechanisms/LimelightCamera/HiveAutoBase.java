package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.util.List;

public abstract class HiveAutoBase extends LinearOpMode {

    protected enum Alliance {
        BLUE,
        RED
    }

    protected Limelight3A limelight;

    protected DcMotor leftMotor;
    protected DcMotor rightMotor;

    protected abstract Alliance getAlliance();

    private static final double SEARCH_POWER = 0.10;

    private static final double TURN_KP = 0.015;

    private static final double MIN_TY = 13.0;
    private static final double MAX_TY = 22.0;

    protected void initializeRobot() {

        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        rightMotor.setDirection(DcMotor.Direction.REVERSE);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.start();

        // AprilTags
        limelight.pipelineSwitch(8);

        sleep(1000);
    }

    protected LLResultTypes.FiducialResult findBestTag() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return null;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {
            return null;
        }

        LLResultTypes.FiducialResult bestTag = null;

        for (LLResultTypes.FiducialResult tag : tags) {

            int id = tag.getFiducialId();

            if (getAlliance() == Alliance.BLUE) {

                if (id < 38 || id > 45) {
                    continue;
                }

            } else {

                if (id < 30 || id > 37) {
                    continue;
                }
            }

            if (bestTag == null ||
                    tag.getTargetArea() >
                            bestTag.getTargetArea()) {

                bestTag = tag;
            }
        }

        return bestTag;
    }

    protected void search() {

        leftMotor.setPower(SEARCH_POWER);
        rightMotor.setPower(-SEARCH_POWER);
    }

    protected void alignToTag(LLResultTypes.FiducialResult tag) {

        double tx = tag.getTargetXDegrees();
        double ty = tag.getTargetYDegrees();

        double turn = -tx * -TURN_KP;

        if (Math.abs(tx) > 10.0) {
            turn = 0;
        }

        double drive = 0;

        if (ty < MIN_TY) {

            drive = 0.20;

        } else if (ty > MAX_TY) {

            drive = -0.20;
        }

        leftMotor.setPower(drive + turn);
        rightMotor.setPower(drive - turn);

        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("Tag", tag.getFiducialId());
        telemetry.addData("TX", tx);
        telemetry.addData("TY", ty);

        telemetry.addData(
                "Ready",
                Math.abs(tx) < 2.0 &&
                        ty >= MIN_TY &&
                        ty <= MAX_TY
        );
    }

    protected void stopDrive() {

        leftMotor.setPower(0);
        rightMotor.setPower(0);
    }
}