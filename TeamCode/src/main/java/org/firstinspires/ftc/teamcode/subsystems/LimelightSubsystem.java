package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

/**
 * Subsystem wrapper for the Limelight 3A in FTC (2026-2027 Biobuzz / general SDK 10.1+ API).
 * Handles pipeline switching, MegaTag2 orientation updates, AprilTag 3D pose estimation,
 * neural detector / color results, and telemetry output.
 */
public class LimelightSubsystem {

    private final Limelight3A limelight;
    private LLResult latestResult;
    private int currentPipeline = BLUE_PIPELINE ;

    // Pipeline index constants — match these to your Limelight web UI configuration
    /**
     * Initializes the Limelight 3A from the FTC HardwareMap.
     *
     * @param hardwareMap The OpMode's HardwareMap
     * @param deviceName  The configured name of the Limelight in the Robot Controller config (e.g., "limelight")
     */
    public LimelightSubsystem(HardwareMap hardwareMap, String deviceName) {
        limelight = hardwareMap.get(Limelight3A.class, deviceName);
        limelight.setPollRateHz(100); // Poll at 100 Hz for low-latency tracking
        setPipeline(BLUE_PIPELINE);
    }

    /**
     * Starts polling the Limelight. Call this in init() or onStart().
     */
    public void start() {
        limelight.start();
    }

    /**
     * Stops polling the Limelight. Call this in stop().
     */
    public void stop() {
        limelight.stop();
    }

    /**
     * Updates cached vision results. Call this once per loop cycle in your OpMode.
     */
    public void update() {
        latestResult = limelight.getLatestResult();
    }

    /**
     * Updates cached vision results AND feeds robot heading to Limelight for MegaTag2 localization.
     * Call this once per loop cycle if using MegaTag2 field localization.
     *
     * @param yawDegrees   Robot heading in degrees (CCW positive, 0 facing away from driver station or field-aligned per LL docs)
     * @param yawRateDegPS Angular velocity in degrees per second (pass 0 if unavailable)
     */
    public void updateWithOrientation(double yawDegrees, double yawRateDegPS) {
        limelight.updateRobotOrientation(yawDegrees);
        latestResult = limelight.getLatestResult();
    }

    /**
     * Switches the active vision pipeline on the Limelight.
     *
     * @param pipelineIndex Pipeline slot (0 - 9)
     */
    public void setPipeline(int pipelineIndex) {
        if (pipelineIndex >= 0 && pipelineIndex <= 9) {
            currentPipeline = pipelineIndex;
            limelight.pipelineSwitch(pipelineIndex);
        }
    }

    public int getCurrentPipeline() {
        return currentPipeline;
    }

    /**
     * Checks if the Limelight currently sees a valid target in the active pipeline.
     */
    public boolean hasValidTarget() {
        return latestResult != null && latestResult.isValid();
    }

    /**
     * Checks if the Limelight currently sees a specific alliance target in the active pipeline.
     * It needs current alliance color as input
     */
    public boolean hasMyAllianceTags(char team) {
        if(hasValidTarget()){
            List<LLResultTypes.FiducialResult> LLTagList;

            LLTagList = getFiducialResults();
            for (LLResultTypes.FiducialResult fiducialResult : LLTagList) {
                int id = fiducialResult.getFiducialId();

                if (id >= 30 && id <= 37 && (team == RED_ALLIANCE)) {
                    return true;
                } else if (id >= 38 && id <= 45 && (team == BLUE_ALLIANCE)) {
                    return true;
                }
            }
            return false;
        }
        return false;
    }

    /**
     * Horizontal offset from crosshair to target in degrees (-29.8 to 29.8 for LL3A).
     */
    public double getTx() {
        return hasValidTarget() ? latestResult.getTx() : 0.0;
    }

    /**
     * Vertical offset from crosshair to target in degrees (-24.85 to 24.85 for LL3A).
     */
    public double getTy() {
        return hasValidTarget() ? latestResult.getTy() : 0.0;
    }

    /**
     * Target area as a percentage of the image (0% to 100%).
     */
    public double getTa() {
        return hasValidTarget() ? latestResult.getTa() : 0.0;
    }

    /**
     * Total vision pipeline + capture latency in milliseconds.
     */
    public double getTotalLatencyMs() {
        if (!hasValidTarget()) return 0.0;
        return latestResult.getParseLatency() + latestResult.getCaptureLatency();
    }

    // =========================================================================
    // AprilTag & Localization Methods
    // =========================================================================

    /**
     * Returns the robot's 3D field pose using MegaTag1 (standard multi-tag solve).
     * Returns null if no valid pose is available.
     */
    public Pose3D getBotPoseMegaTag1() {
        if (!hasValidTarget()) return null;
        return latestResult.getBotpose();
    }

    /**
     * Returns the robot's 3D field pose using MegaTag2 (gyro-fused solve).
     * Requires calling {@link #updateWithOrientation(double, double)} every loop.
     * Returns null if no valid pose is available.
     */
    public Pose3D getBotPoseMegaTag2() {
        if (!hasValidTarget()) return null;
        return latestResult.getBotpose_MT2();
    }

    /**
     * Returns a list of all detected AprilTag fiducials in the current frame.
     */
    public List<LLResultTypes.FiducialResult> getFiducialResults() {
        if (!hasValidTarget()) return Collections.emptyList();
        List<LLResultTypes.FiducialResult> results = latestResult.getFiducialResults();
        return results != null ? results : Collections.emptyList();
    }

    /**
     * Finds a specific AprilTag by its ID and returns its FiducialResult, or null if not visible.
     */
    public LLResultTypes.FiducialResult getTagById(int tagId) {
        for (LLResultTypes.FiducialResult fiducial : getFiducialResults()) {
            if (fiducial.getFiducialId() == tagId) {
                return fiducial;
            }
        }
        return null;
    }

    /**
     * Checks whether the hive cell has tipped or not.
     */
    public boolean isHiveTipped(){
        if (hasValidTarget() && hasMyAllianceTags(RED_ALLIANCE)){
            return true;
        } else if (hasValidTarget() && hasMyAllianceTags(BLUE_ALLIANCE)){
            return true;
        } else {
            return false;
        }

    }

    public Boolean getHiveTipped(char alliance) {
        if (!hasValidTarget()) {
            return null;
        }

        final int audienceMin;
        final int audienceMax;
        final int scoringMin;
        final int scoringMax;
        final boolean initiallyAudienceUp;

        if (alliance == RED_ALLIANCE) {
            scoringMin = RED_TAG_MIN;
            scoringMax = RED_TAG_MIN + 3;
            audienceMin = RED_TAG_MIN + 4;
            audienceMax = RED_TAG_MAX;
            initiallyAudienceUp = true;
        } else if (alliance == BLUE_ALLIANCE) {
            audienceMin = BLUE_TAG_MIN;
            audienceMax = BLUE_TAG_MIN + 3;
            scoringMin = BLUE_TAG_MIN + 4;
            scoringMax = BLUE_TAG_MAX;
            initiallyAudienceUp = false;
        } else {
            return null;
        }

        for (LLResultTypes.FiducialResult tag : getFiducialResults()) {
            int id = tag.getFiducialId();
            boolean audienceTag = id >= audienceMin && id <= audienceMax;
            boolean scoringTag = id >= scoringMin && id <= scoringMax;

            if (!audienceTag && !scoringTag) {
                continue;
            }

            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getOrientation() == null) {
                continue;
            }

            double roll = pose.getOrientation().getRoll();
            boolean cellUp = Math.abs(roll) < 90.0;
            boolean audienceCurrentlyUp = audienceTag ? cellUp : !cellUp;

            return audienceCurrentlyUp != initiallyAudienceUp;
        }

        return null;
    }

    // =========================================================================
    // Neural Detector & Color Target Methods (For Game Elements)
    // =========================================================================

    /**
     * Returns a list of all neural network object detections in the current frame.
     */
    public List<LLResultTypes.DetectorResult> getDetectorResults() {
        if (!hasValidTarget()) return Collections.emptyList();
        List<LLResultTypes.DetectorResult> results = latestResult.getDetectorResults();
        return results != null ? results : Collections.emptyList();
    }

    /**
     * Returns the highest-confidence or largest neural detection matching a specific class name.
     *
     * @param className The label configured in your Limelight neural model
     * @return Matching DetectorResult, or null if none found
     */
    public LLResultTypes.DetectorResult getBestDetectionByClass(String className) {
        LLResultTypes.DetectorResult best = null;
        double maxArea = -1.0;

        for (LLResultTypes.DetectorResult det : getDetectorResults()) {
            if (det.getClassName().equalsIgnoreCase(className) && det.getTargetArea() > maxArea) {
                maxArea = det.getTargetArea();
                best = det;
            }
        }
        return best;
    }

    /**
     * Returns a list of color blob detections in the current frame.
     */
    public List<LLResultTypes.ColorResult> getColorResults() {
        if (!hasValidTarget()) return Collections.emptyList();
        List<LLResultTypes.ColorResult> results = latestResult.getColorResults();
        return results != null ? results : Collections.emptyList();
    }

    // =========================================================================
    // Telemetry & Status
    // =========================================================================

    /**
     * Checks whether the Limelight is actively connected and returning data.
     */
    public boolean isConnected() {
        return limelight.getStatus() != null && limelight.getStatus().getFps() > 0;
    }

    /**
     * Sends formatted diagnostic data to the Driver Station telemetry.
     */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("LL Connected", isConnected());
        telemetry.addData("LL Pipeline", currentPipeline);
        telemetry.addData("LL Valid Target", hasValidTarget());

        if (hasValidTarget()) {
            telemetry.addData("LL tx / ty", "%.2f deg / %.2f deg", getTx(), getTy());
            telemetry.addData("LL Area (ta)", "%.2f%%", getTa());
            telemetry.addData("LL Latency", "%.1f ms", getTotalLatencyMs());
            //telemetry.addData("Tag ID: ",getFiducialResults()[0].getFiducialId());
            Pose3D mt2Pose = getBotPoseMegaTag2();
            if (mt2Pose != null) {
                telemetry.addData("LL MT2 Pose (X, Y, Yaw)", "(%.2f, %.2f, %.1f)",
                        mt2Pose.getPosition().x,
                        mt2Pose.getPosition().y,
                        mt2Pose.getOrientation().getYaw());
            }
        }
    }
}