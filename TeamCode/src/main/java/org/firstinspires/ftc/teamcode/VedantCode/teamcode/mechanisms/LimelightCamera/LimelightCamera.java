package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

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

    public LimelightCamera(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(8);
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    public void update() {

        LLResult result = limelight.getLatestResult();

        targetSpotted = false;
        tagID = -1;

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

        LLResultTypes.FiducialResult fiducial = fiducials.get(0);

        tagID = fiducial.getFiducialId();

        Pose3D targetPoseCamera =
                fiducial.getTargetPoseCameraSpace();

        if (targetPoseCamera == null) {
            tagID = -1;
            return;
        }

        targetSpotted = true;

        x = targetPoseCamera.getPosition().x;
        y = targetPoseCamera.getPosition().y;
        z = targetPoseCamera.getPosition().z;

        double directDistanceMeters =
                Math.sqrt(x * x + y * y + z * z);

        directDistanceInches =
                (directDistanceMeters * 39.3701)
                        - CAMERA_OFFSET_INCHES;

        forwardDistanceInches =
                (z * 39.3701)
                        - CAMERA_OFFSET_INCHES;

        if (Math.abs(z) > 0.001) {
            slope = x / z;
        } else {
            slope = 0.0;
        }

        directionDegrees =
                Math.toDegrees(Math.atan2(x, z));
    }

    public boolean hasTarget() {
        return targetSpotted;
    }

    public boolean seesTag(int wantedTagID) {
        return targetSpotted && tagID == wantedTagID;
    }

    public int getTagID() {
        return tagID;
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
            return "RIGHT";
        }

        if (directionDegrees < -1.5) {
            return "LEFT";
        }

        return "STRAIGHT";
    }
}