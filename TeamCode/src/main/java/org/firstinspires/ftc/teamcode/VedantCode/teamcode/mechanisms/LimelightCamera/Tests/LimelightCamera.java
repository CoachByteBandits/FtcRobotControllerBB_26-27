package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public class LimelightCamera {
    // DEBUG
    private static final boolean DEBUGBYPASSFILTERS = false;
    private int debugRawBlobs = 0;
    private double debugLastArea = 0.0;
    private double debugLastTy = 0.0;
    private double debugLastFloorDist = 0.0;

    private final Limelight3A limelight;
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
    private static final double CAMERAOFFSETINCHES = 6.0;
    private static final double M_TO_IN = 39.3701;

    // bg filter (tune these)
    private static final double MINBLOBAREA = 1.0;
    private static final double MAXBLOBAREA = 30.0;
    private static final double MAXVALIDDISTANCEINCHES = 40.0;

    private final double[] colorDist = new double[4];

    // tune for robot / camera geometry
    private static final double CAMERAHEIGHTINCHES = 8.0;
    private static final double CAMERAMOUNTANGLEDEG = 0; // negative = tilted down
    private static final double TARGETHEIGHTINCHES = 1.5;

    private final Set<Integer> visibleTagIDs = new HashSet<>();
    private final Map<Integer, double[]> tagPositions = new HashMap<>();

    private boolean yellowDetected = false;
    private boolean redDetected = false;
    private boolean blueDetected = false;

    private final double[] colorTx = new double[4];
    private final double[] colorTy = new double[4];
    private final double[] colorArea = new double[4];

    private static final int APRILTAGPIPELINE = 8;
    private static final int BLUECOLORPIPELINE = 1;
    private static final int YELLOWCOLORPIPELINE = 2;
    private static final int REDCOLORPIPELINE = 3;

    private static final int[] FULLCYCLE = {
            APRILTAGPIPELINE, BLUECOLORPIPELINE, YELLOWCOLORPIPELINE, REDCOLORPIPELINE
    };
    private int cycleStep = 0;

    private static final int[] COLORPIPELINES = {
            BLUECOLORPIPELINE, YELLOWCOLORPIPELINE, REDCOLORPIPELINE
    };
    private int colorStep = 0;

    private int lockedPipeline = -1;
    private int currentPipeline = -1;

    // BLUE ALLIANCE
    private static final int[] BLUESCORINGTAGS = {42, 43, 44, 45};
    private static final int[] BLUEAUDIENCETAGS = {38, 39, 40, 41};

    // RED ALLIANCE
    private static final int[] REDSCORINGTAGS = {30, 31, 32, 33};
    private static final int[] REDAUDIENCETAGS = {34, 35, 36, 37};

    public LimelightCamera(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        switchTo(APRILTAGPIPELINE);
    }

    public void start() { limelight.start(); }

    public void stop() { limelight.stop(); }

    private void switchTo(int pipeline) {
        if (currentPipeline != pipeline) {
            limelight.pipelineSwitch(pipeline);
            currentPipeline = pipeline;
        }
    }

    public void updateAll() {
        boolean locked = lockedPipeline != -1;
        int pipeline = locked ? lockedPipeline : FULLCYCLE[cycleStep];
        switchTo(pipeline);

        LLResult result = limelight.getLatestResult();
        if (result == null) return;

        if (pipeline == APRILTAGPIPELINE) {
            readTags(result);
        } else {
            readColor(pipeline, result);
        }

        if (!locked) {
            cycleStep = (cycleStep + 1) % FULLCYCLE.length;
        }
    }

    public void update() {
        switchTo(APRILTAGPIPELINE);
        LLResult result = limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != APRILTAGPIPELINE) return;
        readTags(result);
    }

    public void updateColor() {
        int pipeline = COLORPIPELINES[colorStep];
        switchTo(pipeline);

        LLResult result = limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != pipeline) return;

        readColor(pipeline, result);
        colorStep = (colorStep + 1) % COLORPIPELINES.length;
    }

    public void unlock() { lockedPipeline = -1; }

    // ---------------- results ----------------
    private void readTags(LLResult result) {
        targetSpotted = false;
        tagID = -1;
        visibleTagIDs.clear();
        tagPositions.clear();

        if (!result.isValid()) return;

        tx = result.getTx();
        ty = result.getTy();

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) return;

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            int id = fiducial.getFiducialId();
            visibleTagIDs.add(id);

            Pose3D pose = fiducial.getTargetPoseCameraSpace();
            if (pose == null) continue;

            double px = pose.getPosition().x;
            double py = pose.getPosition().y;
            double pz = pose.getPosition().z;
            tagPositions.put(id, new double[]{px, py, pz});

            // keep the first valid tag as the "main" target (old behavior)
            if (!targetSpotted) {
                tagID = id;
                targetSpotted = true;
                x = px;
                y = py;
                z = pz;

                double directDistanceMeters = Math.sqrt(x * x + y * y + z * z);
                directDistanceInches = (directDistanceMeters * M_TO_IN) - CAMERAOFFSETINCHES;
                forwardDistanceInches = (z * M_TO_IN) - CAMERAOFFSETINCHES;
                slope = Math.abs(z) > 0.001 ? x / z : 0.0;
                directionDegrees = Math.toDegrees(Math.atan2(y, z));
            }
        }
    }

    private void readColor(int pipeline, LLResult result) {
        boolean found = result != null && result.isValid();

        if (found) {
            double area = result.getTa();
            double colorTyVal = result.getTy();

            // floor distance from camera geometry
            double angleDeg = CAMERAMOUNTANGLEDEG + colorTyVal;
            double dist = -1;
            if (angleDeg < -0.5) { // must be looking below horizontal
                dist = (CAMERAHEIGHTINCHES - TARGETHEIGHTINCHES)
                        / Math.tan(Math.toRadians(-angleDeg));
            }

            debugLastArea = area;
            debugLastTy = colorTyVal;
            debugLastFloorDist = dist;

            if (!DEBUGBYPASSFILTERS) {
                found = area >= MINBLOBAREA && area <= MAXBLOBAREA && dist > 0 && dist <= MAXVALIDDISTANCEINCHES;
            }

            if (found) {
                colorTx[pipeline] = result.getTx();
                colorTy[pipeline] = colorTyVal;
                colorArea[pipeline] = area;
                colorDist[pipeline] = dist;
            }
        }

        if (pipeline == BLUECOLORPIPELINE)
            blueDetected = found;
        else if (pipeline == YELLOWCOLORPIPELINE)
            yellowDetected = found;
        else if (pipeline == REDCOLORPIPELINE)
            redDetected = found;

        debugRawBlobs++;
    }

    // tag detect
    public boolean hasTarget() { return targetSpotted; }

    public boolean seesTag(int wantedTagID) { return visibleTagIDs.contains(wantedTagID); }

    private boolean seesAnyTag(int[] tagSet) {
        for (int id : tagSet) {
            if (visibleTagIDs.contains(id)) return true;
        }
        return false;
    }

    public boolean seesBlueScoring() { return seesAnyTag(BLUESCORINGTAGS); }
    public boolean seesBlueAudience() { return seesAnyTag(BLUEAUDIENCETAGS); }
    public boolean seesRedScoring() { return seesAnyTag(REDSCORINGTAGS); }
    public boolean seesRedAudience() { return seesAnyTag(REDAUDIENCETAGS); }

    public boolean seesScoringSide() { return seesBlueScoring() || seesRedScoring(); }
    public boolean seesAudienceSide() { return seesBlueAudience() || seesRedAudience(); }

    public boolean seesYellow() { return yellowDetected; }
    public boolean seesRed() { return redDetected; }
    public boolean seesBlue() { return blueDetected; }
    public boolean seesAnyColor() { return yellowDetected || redDetected || blueDetected; }
    public boolean seesPollen() { return yellowDetected; }
    public boolean seesNectar() { return redDetected || blueDetected; }

    // closest detected color wins
    public int getActiveColorPipeline() {
        int best = -1;
        double bestDist = Double.MAX_VALUE;
        for (int p : COLORPIPELINES) {
            boolean detected = (p == YELLOWCOLORPIPELINE && yellowDetected) || (p == REDCOLORPIPELINE && redDetected) || (p == BLUECOLORPIPELINE && blueDetected);
            if (detected && colorDist[p] < bestDist) {
                bestDist = colorDist[p];
                best = p;
            }
        }
        return best;
    }

    public void lockToActiveColor() {
        int p = getActiveColorPipeline();
        lockedPipeline = p;

        if (p != -1) {
            yellowDetected = (p == YELLOWCOLORPIPELINE) && yellowDetected;
            redDetected = (p == REDCOLORPIPELINE) && redDetected;
            blueDetected = (p == BLUECOLORPIPELINE) && blueDetected;
        }
    }

    // floor distance (in) from front of robot to detected object, -1 if none
    public double getColorDistanceInches() {
        int p = getActiveColorPipeline();
        if (p == -1) return -1;
        return Math.max(0.0, colorDist[p] - CAMERAOFFSETINCHES);
    }

    public String getColorName() {
        int p = getActiveColorPipeline();
        if (p == YELLOWCOLORPIPELINE) return "POLLEN";
        if (p == REDCOLORPIPELINE || p == BLUECOLORPIPELINE) return "NECTAR";
        return "NONE";
    }

    public double getColorTx() {
        int p = getActiveColorPipeline();
        return p == -1 ? 0.0 : colorTx[p];
    }

    public double getColorTy() {
        int p = getActiveColorPipeline();
        return p == -1 ? 0.0 : colorTy[p];
    }

    public double getColorArea() {
        int p = getActiveColorPipeline();
        return p == -1 ? 0 : colorArea[p];
    }

    // ---------------- getters ----------------
    public int getDebugRawBlobs() { return debugRawBlobs; }
    public double getDebugLastArea() { return debugLastArea; }
    public double getDebugLastTy() { return debugLastTy; }
    public double getDebugLastFloorDist() { return debugLastFloorDist; }
    public int getTagID() { return tagID; }
    public Set<Integer> getVisibleTagIDs() { return visibleTagIDs; }
    /** camera-space {x,y,z} in meters for each visible tag (y is DOWN) */
    public Map<Integer, double[]> getTagPositions() { return tagPositions; }
    public double getTx() { return tx; }
    public double getTy() { return ty; }
    public double getX() { return x; }
    public double getY() { return y; }
    public double getZ() { return z; }
    public double getSlope() { return slope; }
    public double getDirectionDegrees() { return directionDegrees; }
    public double getDirectDistanceInches() { return directDistanceInches; }
    public double getForwardDistanceInches() { return forwardDistanceInches; }

    public String getDirection() {
        if (!targetSpotted) return "NO TARGET";
        if (directionDegrees > 1.5) return "UP";
        if (directionDegrees < -1.5) return "DOWN";
        return "STRAIGHT";
    }
}