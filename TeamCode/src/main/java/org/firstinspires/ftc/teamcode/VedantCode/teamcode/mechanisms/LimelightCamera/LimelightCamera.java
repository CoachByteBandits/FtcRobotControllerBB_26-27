package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class LimelightCamera {
    private Limelight3A limelight;
    private boolean targetSpotted = false;
    private int tagID = -1;
    private double tx = 0.0;
    private double ty = 0.0;
    private double x = 0.0;
    private double y = 0.0;
    private double z = 0.0;
    private double slope = 0.0;
    private double directionDegrees = 0.0;
    private double directDistanceInches = 0.0;
    private double forwardDistanceInches = 0.0;
    private final double CAMERA_OFFSET_INCHES = 6.0;

    // Stores every tag visible.
    private final Set<Integer> visibleTagIDs = new HashSet<>();

    private boolean yellowDetected = false;
    private boolean redDetected = false;
    private boolean blueDetected = false;

    private static final int APRILTAG_PIPELINE = 8;
    private static final int COLOR_PIPELINE = 9;

    // BLUE ALLIANCE
    private static final int[] BLUE_SCORING_TAGS = {
            42, 43, 44, 45
    };

    private static final int[] BLUE_AUDIENCE_TAGS = {
            38, 39, 40, 41
    };

    // RED ALLIANCE
    private static final int[] RED_SCORING_TAGS = {
            30, 31, 32, 33
    };

    private static final int[] RED_AUDIENCE_TAGS = {
            34, 35, 36, 37
    };

    public LimelightCamera(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    public void update() {
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        LLResult result = limelight.getLatestResult();

        targetSpotted = false;
        tagID = -1;
        visibleTagIDs.clear();

        if (result == null || !result.isValid()) {
            return;
        }

        tx = result.getTx();
        ty = result.getTy();

        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            return;
        }

        // Save visible tags
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            visibleTagIDs.add(fiducial.getFiducialId());
        }

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            Pose3D targetPoseCamera =
                    fiducial.getTargetPoseCameraSpace();

            if (targetPoseCamera == null) {
                continue;
            }

            tagID = fiducial.getFiducialId();
            targetSpotted = true;

            x = targetPoseCamera.getPosition().x;
            y = targetPoseCamera.getPosition().y;
            z = targetPoseCamera.getPosition().z;

            double directDistanceMeters =
                    Math.sqrt(x * x + y * y + z * z);

            directDistanceInches =
                    (directDistanceMeters * 39.3701) - CAMERA_OFFSET_INCHES;

            forwardDistanceInches =
                    (z * 39.3701) - CAMERA_OFFSET_INCHES;

            if (Math.abs(z) > 0.001) {
                slope = x / z;
            } else {
                slope = 0.0;
            }

            directionDegrees =
                    Math.toDegrees(Math.atan2(y, z));

            break;
        }
    }

    public void updateColor() {
        limelight.pipelineSwitch(COLOR_PIPELINE);
        LLResult result = limelight.getLatestResult();

        yellowDetected = false;
        redDetected = false;
        blueDetected = false;

        if (result == null || !result.isValid()) {
            return;
        }

        List<LLResultTypes.ColorResult> colors =
                result.getColorResults();

        if (colors != null && !colors.isEmpty()) {
            yellowDetected = true;
        }
    }

    // detecting tags

    public boolean hasTarget() {
        return targetSpotted;
    }

    public boolean seesTag(int wantedTagID) {
        return visibleTagIDs.contains(wantedTagID);
    }

    private boolean seesAnyTag(int[] tagSet) {
        for (int id : tagSet) {
            if (visibleTagIDs.contains(id)) {
                return true;
            }
        }
        return false;
    }

    // alliance + side

    public boolean seesBlueScoring() {
        return seesAnyTag(BLUE_SCORING_TAGS);
    }

    public boolean seesBlueAudience() {
        return seesAnyTag(BLUE_AUDIENCE_TAGS);
    }

    public boolean seesRedScoring() {
        return seesAnyTag(RED_SCORING_TAGS);
    }

    public boolean seesRedAudience() {
        return seesAnyTag(RED_AUDIENCE_TAGS);
    }

    // Any scoring HIVE.
    public boolean seesScoringSide() {
        return seesBlueScoring() || seesRedScoring();
    }

    // Any audience HIVE.
    public boolean seesAudienceSide() {
        return seesBlueAudience() || seesRedAudience();
    }

    // COLORS

    public boolean seesYellow() {
        return yellowDetected;
    }

    public boolean seesRed() {
        return redDetected;
    }

    public boolean seesBlue() {
        return blueDetected;
    }

    // GETTERS

    public int getTagID() {
        return tagID;
    }

    public Set<Integer> getVisibleTagIDs() {
        return visibleTagIDs;
    }

    public double getTx() {
        return tx;
    }

    public double getTy() {
        return ty;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getZ() {
        return z;
    }

    public double getSlope() {
        return slope;
    }

    public double getDirectionDegrees() {
        return directionDegrees;
    }

    public double getDirectDistanceInches() {
        return directDistanceInches;
    }

    public double getForwardDistanceInches() {
        return forwardDistanceInches;
    }

    public String getDirection() {
        if (!targetSpotted) {
            return "NO TARGET";
        }

        if (directionDegrees > 1.5) {
            return "UP";
        }

        if (directionDegrees < -1.5) {
            return "DOWN";
        }

        return "STRAIGHT";
    }
}