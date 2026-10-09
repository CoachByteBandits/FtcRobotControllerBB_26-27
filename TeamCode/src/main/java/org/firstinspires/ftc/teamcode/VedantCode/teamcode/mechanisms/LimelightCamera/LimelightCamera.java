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
    //DEGUG VARIABLES
    private static final boolean DEBUG_BYPASS_FILTERS = false; // true = skip area/distance checks
    private int debugRawBlobs = 0;
    private double debugLastArea = 0.0;
    private double debugLastTy = 0.0;
    private double debugLastFloorDist = 0.0;
    //DEBUG VARIABLES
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
    // bg filter (tune these)
    private static final double MIN_BLOB_AREA = 0.05;            // % of image; rejects specks
    private static final double MAX_BLOB_AREA = 30.0;            // % of image; rejects walls/huge shapes
    private static final double MAX_VALID_DISTANCE_INCHES = 40.0; // ignore anything farther than this

    private final double[] colorDist = new double[4]; // floor distance per color pipeline
//tune for robot, camera geometry
    private static final double CAMERA_HEIGHT_INCHES = 8.0;     // lens height off the floor
    private static final double CAMERA_MOUNT_ANGLE_DEG = -20.0; // negative = tilted down
    private static final double TARGET_HEIGHT_INCHES = 1.5;     // height of the object's center


    private final Set<Integer> visibleTagIDs = new HashSet<>();

    private boolean yellowDetected = false;
    private boolean redDetected = false;
    private boolean blueDetected = false;


    private final double[] colorTx = new double[4];
    private final double[] colorTy = new double[4];

    private static final int APRILTAG_PIPELINE = 8;
    private static final int BLUECOLOR_PIPELINE = 1;
    private static final int YELLOWCOLOR_PIPELINE = 2;
    private static final int REDCOLOR_PIPELINE = 3;

    private static final int[] FULL_CYCLE = {
            APRILTAG_PIPELINE,
            BLUECOLOR_PIPELINE,
            YELLOWCOLOR_PIPELINE,
            REDCOLOR_PIPELINE
    };
    private int cycleStep = 0;

    private static final int[] COLOR_PIPELINES = {
            BLUECOLOR_PIPELINE, YELLOWCOLOR_PIPELINE, REDCOLOR_PIPELINE
    };
    private int colorStep = 0;

    private int lockedPipeline = -1;

    private int currentPipeline = -1;

    // BLUE ALLIANCE
    private static final int[] BLUE_SCORING_TAGS = {42, 43, 44, 45};
    private static final int[] BLUE_AUDIENCE_TAGS = {38, 39, 40, 41};

    // RED ALLIANCE
    private static final int[] RED_SCORING_TAGS = {30, 31, 32, 33};
    private static final int[] RED_AUDIENCE_TAGS = {34, 35, 36, 37};

    public LimelightCamera(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        switchTo(APRILTAG_PIPELINE);
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    private void switchTo(int pipeline) {
        if (currentPipeline != pipeline) {
            limelight.pipelineSwitch(pipeline);
            currentPipeline = pipeline;
        }
    }

    public void updateAll() {
        boolean locked = lockedPipeline != -1;
        int pipeline = locked ? lockedPipeline : FULL_CYCLE[cycleStep];
        switchTo(pipeline);

        LLResult result = limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != pipeline) {
            return;
        }

        if (pipeline == APRILTAG_PIPELINE) {
            readTags(result);
        } else {
            readColor(pipeline, result);
        }

        if (!locked) {
            cycleStep = (cycleStep + 1) % FULL_CYCLE.length;
        }
    }

    public void update() {
        switchTo(APRILTAG_PIPELINE);
        LLResult result = limelight.getLatestResult();

        if (result == null || result.getPipelineIndex() != APRILTAG_PIPELINE) {
            return;
        }

        readTags(result);
    }

    public void updateColor() {
        int pipeline = COLOR_PIPELINES[colorStep];
        switchTo(pipeline);

        LLResult result = limelight.getLatestResult();
        if (result == null || result.getPipelineIndex() != pipeline) {
            return;
        }

        readColor(pipeline, result);
        colorStep = (colorStep + 1) % COLOR_PIPELINES.length;
    }

    public void unlock() {
        lockedPipeline = -1;
    }
    //results
    private void readTags(LLResult result) {
        targetSpotted = false;
        tagID = -1;
        visibleTagIDs.clear();

        if (!result.isValid()) {
            return;
        }

        tx = result.getTx();
        ty = result.getTy();

        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            return;
        }

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            visibleTagIDs.add(fiducial.getFiducialId());
        }

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            Pose3D targetPoseCamera = fiducial.getTargetPoseCameraSpace();

            if (targetPoseCamera == null) {
                continue;
            }

            tagID = fiducial.getFiducialId();
            targetSpotted = true;

            x = targetPoseCamera.getPosition().x;
            y = targetPoseCamera.getPosition().y;
            z = targetPoseCamera.getPosition().z;

            double directDistanceMeters = Math.sqrt(x * x + y * y + z * z);

            directDistanceInches =
                    (directDistanceMeters * 39.3701) - CAMERA_OFFSET_INCHES;

            forwardDistanceInches =
                    (z * 39.3701) - CAMERA_OFFSET_INCHES;

            if (Math.abs(z) > 0.001) {
                slope = x / z;
            } else {
                slope = 0.0;
            }

            directionDegrees = Math.toDegrees(Math.atan2(y, z));

            break;
        }
    }

    private void readColor(int pipeline, LLResult result) {
        List<LLResultTypes.ColorResult> colors = result.getColorResults();

        LLResultTypes.ColorResult best = null;
        double bestDist = Double.MAX_VALUE;

        if (result.isValid() && colors != null) {
            debugRawBlobs = (colors == null) ? 0 : colors.size();

            if (result.isValid() && colors != null) {
                for (LLResultTypes.ColorResult c : colors) {
                    double area = c.getTargetArea();
                    double d = floorDistance(c.getTargetYDegrees());

                    debugLastArea = area;
                    debugLastTy = c.getTargetYDegrees();
                    debugLastFloorDist = d;

                    if (!DEBUG_BYPASS_FILTERS) {
                        if (area < MIN_BLOB_AREA || area > MAX_BLOB_AREA) continue;
                        if (d < 0 || d > MAX_VALID_DISTANCE_INCHES) continue;
                    } else if (d < 0) {
                        d = 0; // keep it selectable while debugging
                    }

                    if (d < bestDist) {
                        bestDist = d;
                        best = c;
                    }
                }
            }
        }

        boolean found = best != null;

        if (found) {
            colorTx[pipeline] = best.getTargetXDegrees();
            colorTy[pipeline] = best.getTargetYDegrees();
            colorDist[pipeline] = bestDist;
        }

        if (pipeline == BLUECOLOR_PIPELINE) {
            blueDetected = found;
        } else if (pipeline == YELLOWCOLOR_PIPELINE) {
            yellowDetected = found;
        } else if (pipeline == REDCOLOR_PIPELINE) {
            redDetected = found;
        }
    }

    private double floorDistance(double tyDegrees) {
        double angleRad = Math.toRadians(CAMERA_MOUNT_ANGLE_DEG + tyDegrees);
        double tan = Math.tan(angleRad);
        if (Math.abs(tan) < 0.001) return -1;

        double d = (TARGET_HEIGHT_INCHES - CAMERA_HEIGHT_INCHES) / tan;
        return d < 0 ? -1 : d;
    }

//tag detect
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

    public boolean seesBlueScoring() { return seesAnyTag(BLUE_SCORING_TAGS); }
    public boolean seesBlueAudience() { return seesAnyTag(BLUE_AUDIENCE_TAGS); }
    public boolean seesRedScoring() { return seesAnyTag(RED_SCORING_TAGS); }
    public boolean seesRedAudience() { return seesAnyTag(RED_AUDIENCE_TAGS); }

    public boolean seesScoringSide() { return seesBlueScoring() || seesRedScoring(); }
    public boolean seesAudienceSide() { return seesBlueAudience() || seesRedAudience(); }


    public boolean seesYellow() { return yellowDetected; }
    public boolean seesRed() { return redDetected; }
    public boolean seesBlue() { return blueDetected; }

    public boolean seesAnyColor() {
        return yellowDetected || redDetected || blueDetected;
    }

    // Which color pipeline we're currently tracking (yellow > red > blue), or -1
    // Closest detected color wins (instead of a fixed yellow > red > blue order)
    public int getActiveColorPipeline() {
        int best = -1;
        double bestDist = Double.MAX_VALUE;
        for (int p : COLOR_PIPELINES) {
            boolean detected = (p == YELLOWCOLOR_PIPELINE && yellowDetected)
                    || (p == REDCOLOR_PIPELINE && redDetected)
                    || (p == BLUECOLOR_PIPELINE && blueDetected);
            if (detected && colorDist[p] < bestDist) {
                bestDist = colorDist[p];
                best = p;
            }
        }
        return best;
    }

    //stays one detected color pipeline
    public void lockToActiveColor() {
        int p = getActiveColorPipeline();
        lockedPipeline = p;

        //while locked, other pipelines aren't refreshed, so clear stale flags
        if (p != -1) {
            yellowDetected = (p == YELLOWCOLOR_PIPELINE) && yellowDetected;
            redDetected = (p == REDCOLOR_PIPELINE) && redDetected;
            blueDetected = (p == BLUECOLOR_PIPELINE) && blueDetected;
        }
    }
    // floor distance (inch) from front of the robot to detected object.
    // returns -1 if no color seen or the geometry doesn't produce a valid answer.
    public double getColorDistanceInches() {
        int p = getActiveColorPipeline();
        if (p == -1) return -1;
        return Math.max(0.0, colorDist[p] - CAMERA_OFFSET_INCHES);
    }

    // yellow = POLLEN, blue/red = NECTAR
    public String getColorName() {
        int p = getActiveColorPipeline();
        if (p == YELLOWCOLOR_PIPELINE) return "POLLEN";
        if (p == REDCOLOR_PIPELINE || p == BLUECOLOR_PIPELINE) return "NECTAR";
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

//GETTERS
    public int getDebugRawBlobs() { return debugRawBlobs; }
    public double getDebugLastArea() { return debugLastArea; }
    public double getDebugLastTy() { return debugLastTy; }
    public double getDebugLastFloorDist() { return debugLastFloorDist; }
    public int getTagID() { return tagID; }
    public Set<Integer> getVisibleTagIDs() { return visibleTagIDs; }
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