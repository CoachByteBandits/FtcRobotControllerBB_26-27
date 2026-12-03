package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Limelight;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.PIDController;

import java.util.List;
import java.util.Random;

@Autonomous(name = "FullLimelightCode", group = "PID")
public class FullLimelightCode_BackUp extends LinearOpMode {

    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    private DcMotor intakeMotor;

    static final int INTAKE_TICKS = 2000;
    static final double INTAKE_POWER = 1.0;

    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    static final double DRIVE_KP = 0.05;
    static final double DRIVE_KI = 0.0;
    static final double DRIVE_KD = 0.002;

    static final double TURN_KP = 2.0;
    static final double TURN_KI = 0.0;
    static final double TURN_KD = 0.05;

    static final double STRAFE_KP = 0.06;
    static final double STRAFE_KI = 0.0;
    static final double STRAFE_KD = 0.002;

    static final double POWER_SCALE = 0.8;

    static final double HOLD_TURN_LIMIT = 0.5;

    static final double MIN_STRAFE_POWER = 0.22;
    static final double MIN_DRIVE_POWER = 0.15;
    static final double MIN_TURN_POWER = 0.12;
    static final double MIN_POWER_DEADBAND_IN = 0.6;
    static final double MIN_TURN_DEADBAND_RAD = Math.toRadians(1.5);

    static final boolean SWAP_XY = true;
    static final double X_SIGN = -1;
    static final double Y_SIGN = 1;
    static final double H_SIGN = 1;

    static final double PINPOINT_OFFSET_X = -82;
    static final double PINPOINT_OFFSET_Y = -123;

    static final double TILE_IN = 24;

    static final double START_X = 0 * TILE_IN;
    static final double START_Y = 0 * TILE_IN;
    static final double START_HEADING_DEG = 0;

    private static final long GOTO_TIMEOUT_MS = 3500;

    private static final double POSITION_TOLERANCE_IN = 2.0;
    private static final double HEADING_TOLERANCE_DEG = 4.0;

    private static final long MOVEMENT_TIMEOUT_MS = 2000;
    private static final long MOVEMENT_TIMEOUT_PER_INCH_MS = 60;

    private static final int POLLEN_PIPELINE = 2;
    private static final int APRILTAG_PIPELINE = 8;

    private static final double POLLEN_MIN_AREA = 0.02;
    private static final double POLLEN_TARGET_AREA = 15.0;
    private static final long INTAKE_SPINUP_MS = 200;

    private static final int POLLEN_CONFIRM_FRAMES = 3;
    private static final int POLLEN_LOST_FRAMES = 25;
    private static final long POLLEN_TIMEOUT_MS = 8000;

    private static final double POLLEN_APPROACH_STEP_IN = 10.0;
    private static final double POLLEN_COLLECT_IN = 10.0;
    private static final double POLLEN_EXTRA_FORWARD_IN = 2.0;

    private static final double SCAN_TURN_POWER = 0.30;
    private static final double SCAN_LEAD_DEG = 25.0;
    private static final double SCAN_MAX_DEG = 360.0;
    private static final long SCAN_TIMEOUT_MS = 9000;
    private static final int SCAN_CONFIRM_FRAMES = 3;
    private static final int SCAN_ATTEMPTS = 2;
    private static final long SCAN_SETTLE_MS = 250;
    private static final double FALLBACK_DRIVE_IN = 28.0;
    private static final int POLLEN_CHAIN_ROUNDS = 3;
    private static final double CHAIN_MOVE_IN = 20.0;
    private static final double CHAIN_HEADING_DEG = 0.0;
    private static final Mode FORCED_MODE = null;
    private static final long INTAKE_HOLD_MS = 600;

    private static final double MAX_RESULT_STALENESS_MS = 300;
    private static final long PIPELINE_SETTLE_TIMEOUT_MS = 1500;

    private static final double CAMERA_TX_SIGN = 1.0;
    private static final double POLLEN_HEADING_GAIN = 0.8;
    private static final double TAG_HEADING_GAIN = 0.8;

    private static final int HIVE_TAG_ID = -1;

    private static final double FAR_TAG_DISTANCE_M = 2.0;
    private static final double NEAR_TAG_DISTANCE_M = 1.0;

    private static final double FAR_SHOOT_DISTANCE_M = 1.40;
    private static final double MID_SHOOT_DISTANCE_M = 1.00;
    private static final double NEAR_SHOOT_DISTANCE_M = 0.75;

    private static final double TAG_DISTANCE_TOLERANCE_M = 0.08;
    private static final double TAG_LATERAL_TOLERANCE_M = 0.06;
    private static final long TAG_CORRECTION_PERIOD_MS = 300;
    private static final int TAG_SETTLED_FRAMES = 5;
    private static final long TAG_SEARCH_TIMEOUT_MS = 3000;
    private static final long TAG_ALIGN_TIMEOUT_MS = 4000;

    private static final double M_TO_IN = 39.3701;

    private final PIDController drivePID =
            new PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD);

    private final PIDController headingPID =
            new PIDController(TURN_KP, TURN_KI, TURN_KD);

    private final PIDController strafePID =
            new PIDController(STRAFE_KP, STRAFE_KI, STRAFE_KD);

    private volatile double targetFieldX;
    private volatile double targetFieldY;
    private volatile double targetHeadingDegrees;

    private Thread controlThread;
    private final Object targetLock = new Object();
    private volatile boolean controlRunning = false;
    private volatile boolean resetPIDs = false;
    private volatile double maxTurnPower = HOLD_TURN_LIMIT;

    private volatile double posErrorNow = 999;
    private volatile double headingErrorNowDeg = 999;
    private volatile double currentXNow, currentYNow, currentHeadingNowDeg;

    private volatile boolean controlOwnsPinpoint = false;
    private volatile double[] poseSnapshot = new double[]{0, 0, 0};

    private volatile boolean tagVisible = false;
    private volatile double latestTX = 0;
    private volatile double tagDistanceM = -1;
    private volatile double tagForwardM = -1;
    private volatile double tagLateralM = 0;
    private volatile int selectedTagID = -1;

    private volatile String cameraMode = "Starting";

    private enum Mode {POLLEN, APRILTAG}

    private Mode mode = Mode.POLLEN;
    private boolean intakeStarted = false;

    private double scanSwept = 0;
    private int pollensCollected = 0;
    private String lastReject = "none yet";

    private int llPolls = 0;
    private int llValidPolls = 0;
    private int llGoodPolls = 0;
    private int llCurrentStreak = 0;
    private int llLongestStreak = 0;
    private double llMaxTa = 0;
    private int moveTimeouts = 0;
    private String lastMoveInfo = "none";
    private String pollenStatus = "idle";

    @Override
    public void runOpMode() {

        leftFrontDrive = hardwareMap.get(DcMotor.class, "leftFrontDrive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightFrontDrive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "leftBackDrive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightBackDrive");

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);

        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pinpoint.setOffsets(
                PINPOINT_OFFSET_X,
                PINPOINT_OFFSET_Y,
                DistanceUnit.MM
        );

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        limelight.start();
        limelight.pipelineSwitch(POLLEN_PIPELINE);

        while (!isStarted() && !isStopRequested()) {
            pinpoint.update();
            Pose2D p = pinpoint.getPosition();
            double[] f = readPose();

            LLResult r = limelight.getLatestResult();
            boolean pollenVisible = recordPollenFrame(r);

            telemetry.addLine("Start Robot Parallel to Hive");
            telemetry.addLine("INIT TEST: push robot by hand (do not press Start)");
            telemetry.addData("POLLEN VISIBLE (good frame)", pollenVisible);
            telemetry.addData("Field X (up = RIGHT)", "%.2f", f[0]);
            telemetry.addData("Field Y (up = FORWARD)", "%.2f", f[1]);
            telemetry.addData("Heading (up = CCW)", "%.1f", f[2]);
            telemetry.addLine("--- raw Pinpoint values ---");
            telemetry.addData("Raw X", "%.2f", p.getX(DistanceUnit.INCH));
            telemetry.addData("Raw Y", "%.2f", p.getY(DistanceUnit.INCH));
            telemetry.addData("Raw Heading", "%.1f", p.getHeading(AngleUnit.DEGREES));
            addLimelightDiagnostics(true);
            telemetry.update();
            sleep(30);
        }

        if (isStopRequested()) {
            limelight.stop();
            stopMotors();
            return;
        }

        pinpoint.resetPosAndIMU();
        sleep(500);

        resetLimelightCounters();

        double[] start = readPose();
        poseSnapshot = start;
        targetFieldX = start[0];
        targetFieldY = start[1];
        targetHeadingDegrees = start[2];

        controlOwnsPinpoint = true;
        controlRunning = true;
        controlThread = new Thread(this::controlLoop);
        controlThread.start();

        try {
            runAutonomous();
        } finally {
            controlRunning = false;
            controlThread.interrupt();
            try {
                controlThread.join(500);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
            stopMotors();
            limelight.stop();
        }
    }

    private void runAutonomous() {

        if (FORCED_MODE != null) {
            mode = FORCED_MODE;
        } else {
            mode = new Random().nextBoolean() ? Mode.POLLEN : Mode.APRILTAG;
        }
        cameraMode = mode == Mode.POLLEN ? "Pollen" : "AprilTag";
        switchPipeline(mode == Mode.POLLEN ? POLLEN_PIPELINE : APRILTAG_PIPELINE);

        if (mode == Mode.POLLEN) {
            runPollenMode();
        } else {
            runAprilTagMode();
        }

        holdPoseFor(1000, targetHeadingDegrees);

        while (opModeIsActive()) {
            updateTelemetry();
            sleep(30);
        }
    }

    private void runPollenMode() {

        for (int round = 0; round < POLLEN_CHAIN_ROUNDS && opModeIsActive(); round++) {

            boolean collected = false;

            for (int attempt = 0; attempt < SCAN_ATTEMPTS && !collected && opModeIsActive(); attempt++) {
                if (scanForTarget()) {
                    collected = detectAndCollectPollen(POLLEN_TIMEOUT_MS);
                } else {
                    break;
                }
            }

            if (collected) {
                pollensCollected++;
            }

            limelight.captureSnapshot("pollen_round_" + round + (collected ? "_collected" : "_missed"));

            if (round < POLLEN_CHAIN_ROUNDS - 1 && opModeIsActive()) {
                pollenStatus = collected ? "collected - moving to next spot" : "none found - moving to next spot";
                driveStraight(collected ? CHAIN_MOVE_IN : FALLBACK_DRIVE_IN, CHAIN_HEADING_DEG);
            }
        }
    }

    private void runAprilTagMode() {

        boolean aligned = false;

        for (int attempt = 0; attempt < SCAN_ATTEMPTS && !aligned && opModeIsActive(); attempt++) {
            if (scanForTarget()) {
                aligned = alignAndApproachHive();
            } else {
                break;
            }
        }

        if (!aligned) {
            driveStraight(FALLBACK_DRIVE_IN, getPose()[2]);
            alignAndApproachHive();
        }
    }

    private boolean scanForTarget() {

        boolean pollen = mode == Mode.POLLEN;

        cameraMode = pollen ? "Scanning: pollen" : "Scanning: AprilTag";
        pollenStatus = "scanning";
        maxTurnPower = SCAN_TURN_POWER;
        scanSwept = 0;
        resetPIDs = true;

        double lastHeading = getPose()[2];
        long end = System.currentTimeMillis() + SCAN_TIMEOUT_MS;
        int streak = 0;
        boolean found = false;

        while (opModeIsActive() && System.currentTimeMillis() < end && scanSwept < SCAN_MAX_DEG) {

            boolean seen = pollen ? recordPollenFrame(limelight.getLatestResult()) : readHiveTag();
            streak = seen ? streak + 1 : 0;

            if (streak >= SCAN_CONFIRM_FRAMES) {
                found = true;
                break;
            }

            double[] pose = getPose();
            scanSwept += Math.abs(normalizeDegrees(pose[2] - lastHeading));
            lastHeading = pose[2];

            synchronized (targetLock) {
                targetFieldX = pose[0];
                targetFieldY = pose[1];
                targetHeadingDegrees = pose[2] + SCAN_LEAD_DEG;
            }

            updateTelemetry();
            sleep(20);
        }

        if (found && pollen) {
            startIntake();
            pollenStatus = "pollen seen - intake ON";
        }

        holdCurrentPose();
        maxTurnPower = HOLD_TURN_LIMIT;
        resetPIDs = true;

        if (found) {
            sleep(SCAN_SETTLE_MS);
        } else {
            pollenStatus = "scan found nothing";
        }

        return found;
    }

    private double normalizeDegrees(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }

    private boolean detectAndCollectPollen(long timeoutMs) {

        cameraMode = "Pollen";
        pollenStatus = "searching";

        if (intakeStarted) {
            holdCurrentPose();
            pollenStatus = "intake ON, spinning up";
            updateTelemetry();
            sleep(INTAKE_SPINUP_MS);
        }

        if (!switchPipeline(POLLEN_PIPELINE)) {
            telemetry.addLine("WARNING: pollen pipeline switch not confirmed");
            telemetry.update();
        }

        limelight.captureSnapshot("pollen_start");
        maxTurnPower = HOLD_TURN_LIMIT;

        long end = System.currentTimeMillis() + timeoutMs;
        int streak = 0;
        int missed = 0;
        boolean confirmed = false;

        while (opModeIsActive() && System.currentTimeMillis() < end) {

            LLResult result = limelight.getLatestResult();
            boolean good = recordPollenFrame(result);

            if (good) {
                streak++;
                missed = 0;
                if (!confirmed && streak >= POLLEN_CONFIRM_FRAMES) {
                    confirmed = true;

                    if (!intakeStarted) {
                        startIntake();
                        holdCurrentPose();
                        pollenStatus = "pollen detected - intake ON, spinning up";
                        updateTelemetry();
                        sleep(INTAKE_SPINUP_MS);
                        continue;
                    }
                }
            } else {
                streak = 0;
                if (confirmed) {
                    missed++;
                }
            }

            if (confirmed && good) {
                double tx = result.getTx();
                double ta = result.getTa();

                if (ta >= POLLEN_TARGET_AREA) {
                    pollenStatus = "on top of pollen (area target)";
                    holdCurrentPose();
                    break;
                }

                pollenStatus = intakeStarted ? "approaching, intake ON" : "approaching";

                double[] pose = getPose();
                double heading = Math.toRadians(pose[2]);

                synchronized (targetLock) {
                    targetHeadingDegrees = pose[2] - CAMERA_TX_SIGN * POLLEN_HEADING_GAIN * tx;
                    targetFieldX = pose[0] - POLLEN_APPROACH_STEP_IN * Math.sin(heading);
                    targetFieldY = pose[1] + POLLEN_APPROACH_STEP_IN * Math.cos(heading);
                }

            } else if (confirmed && missed >= POLLEN_LOST_FRAMES) {

                pollenStatus = "pollen left frame - assuming arrived";
                holdCurrentPose();
                break;

            } else if (confirmed) {
                pollenStatus = "briefly lost";
            } else {
                pollenStatus = "searching (need " + POLLEN_CONFIRM_FRAMES + " good frames)";
            }

            updateTelemetry();
            sleep(30);
        }

        if (!confirmed) {
            pollenStatus = "NOT FOUND - continuing";
            stopIntake();
            holdCurrentPose();
            return false;
        }

        if (!intakeStarted) {
            startIntake();
        }

        holdCurrentPose();
        double[] pose = getPose();
        pollenStatus = "collecting";
        driveStraight(POLLEN_COLLECT_IN + POLLEN_EXTRA_FORWARD_IN, pose[2]);

        pollenStatus = "intake holding";
        holdPoseFor(INTAKE_HOLD_MS, pose[2]);

        stopIntake();
        pollenStatus = "collected";
        return true;
    }

    private void startIntake() {
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setPower(INTAKE_POWER);
        intakeStarted = true;
    }

    private void stopIntake() {
        intakeMotor.setPower(0);
        intakeStarted = false;
    }

    private boolean recordPollenFrame(LLResult result) {
        llPolls++;

        if (result == null) {
            llCurrentStreak = 0;
            lastReject = "result is null";
            return false;
        }

        boolean valid = result.isValid();
        if (valid) {
            llValidPolls++;
        }

        boolean rightPipeline = result.getPipelineIndex() == POLLEN_PIPELINE;
        boolean fresh = result.getStaleness() < MAX_RESULT_STALENESS_MS;
        double ta = valid ? result.getTa() : 0;

        if (valid && ta > llMaxTa) {
            llMaxTa = ta;
        }

        boolean good = valid && rightPipeline && fresh && ta > POLLEN_MIN_AREA;

        if (good) {
            llGoodPolls++;
            llCurrentStreak++;
            if (llCurrentStreak > llLongestStreak) {
                llLongestStreak = llCurrentStreak;
            }
            lastReject = "none (good frame)";
        } else {
            llCurrentStreak = 0;
            if (!valid) {
                lastReject = "not valid (pipeline sees no target)";
            } else if (!rightPipeline) {
                lastReject = "wrong pipeline " + result.getPipelineIndex();
            } else if (!fresh) {
                lastReject = "stale " + result.getStaleness() + " ms";
            } else {
                lastReject = "area too small " + ta;
            }
        }

        return good;
    }

    private void resetLimelightCounters() {
        llPolls = 0;
        llValidPolls = 0;
        llGoodPolls = 0;
        llCurrentStreak = 0;
        llLongestStreak = 0;
        llMaxTa = 0;
    }

    private boolean alignAndApproachHive() {

        cameraMode = "AprilTag";
        tagVisible = false;
        maxTurnPower = HOLD_TURN_LIMIT;

        if (!switchPipeline(APRILTAG_PIPELINE)) {
            telemetry.addLine("WARNING: AprilTag pipeline switch not confirmed");
            telemetry.update();
        }

        long searchEnd = System.currentTimeMillis() + TAG_SEARCH_TIMEOUT_MS;
        boolean found = false;

        while (opModeIsActive() && System.currentTimeMillis() < searchEnd) {
            if (readHiveTag()) {
                found = true;
                break;
            }
            telemetry.addLine("Searching for hive AprilTag");
            updateTelemetry();
            sleep(30);
        }

        if (!found) {
            tagVisible = false;
            cameraMode = "PID hold (no tag)";
            telemetry.addLine("No AprilTag found - continuing");
            telemetry.update();
            return false;
        }

        double desiredDistance;
        if (tagForwardM > FAR_TAG_DISTANCE_M) {
            desiredDistance = FAR_SHOOT_DISTANCE_M;
        } else if (tagForwardM > NEAR_TAG_DISTANCE_M) {
            desiredDistance = MID_SHOOT_DISTANCE_M;
        } else {
            desiredDistance = NEAR_SHOOT_DISTANCE_M;
        }

        long alignEnd = System.currentTimeMillis() + TAG_ALIGN_TIMEOUT_MS;
        long lastCorrection = 0;
        int settledFrames = 0;

        while (opModeIsActive() && System.currentTimeMillis() < alignEnd) {

            if (readHiveTag()) {
                double forwardErrM = tagForwardM - desiredDistance;

                boolean within =
                        Math.abs(forwardErrM) < TAG_DISTANCE_TOLERANCE_M
                                && Math.abs(tagLateralM) < TAG_LATERAL_TOLERANCE_M
                                && Math.abs(headingErrorNowDeg) < HEADING_TOLERANCE_DEG;

                if (within) {
                    settledFrames++;
                    if (settledFrames >= TAG_SETTLED_FRAMES) {
                        break;
                    }
                } else {
                    settledFrames = 0;

                    long now = System.currentTimeMillis();
                    if (now - lastCorrection >= TAG_CORRECTION_PERIOD_MS) {
                        lastCorrection = now;

                        double forwardIn = forwardErrM * M_TO_IN;
                        double rightIn = tagLateralM * M_TO_IN;

                        double[] pose = getPose();
                        double h = Math.toRadians(pose[2]);

                        synchronized (targetLock) {
                            targetFieldX = pose[0] + rightIn * Math.cos(h) - forwardIn * Math.sin(h);
                            targetFieldY = pose[1] + rightIn * Math.sin(h) + forwardIn * Math.cos(h);
                        }
                    }
                }
            }

            updateTelemetry();
            sleep(30);
        }

        cameraMode = "PID hold";
        return true;
    }

    private boolean readHiveTag() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()
                || result.getPipelineIndex() != APRILTAG_PIPELINE
                || result.getStaleness() > MAX_RESULT_STALENESS_MS) {
            tagVisible = false;
            return false;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            tagVisible = false;
            return false;
        }

        LLResultTypes.FiducialResult chosen = null;
        for (LLResultTypes.FiducialResult t : tags) {
            if (HIVE_TAG_ID < 0 || t.getFiducialId() == HIVE_TAG_ID) {
                chosen = t;
                break;
            }
        }
        if (chosen == null) {
            tagVisible = false;
            return false;
        }

        Pose3D tagPose = chosen.getTargetPoseCameraSpace();

        double yaw = tagPose.getOrientation().getYaw(AngleUnit.DEGREES);
        double pitch = tagPose.getOrientation().getPitch(AngleUnit.DEGREES);
        double roll = tagPose.getOrientation().getRoll(AngleUnit.DEGREES);

        telemetry.addData("Tag Yaw", yaw);
        telemetry.addData("Tag Pitch", pitch);
        telemetry.addData("Tag Roll", roll);



        if (tagPose == null) {
            tagVisible = false;
            return false;
        }

        double x = tagPose.getPosition().x;
        double z = tagPose.getPosition().z;

        selectedTagID = chosen.getFiducialId();
        tagLateralM = x;
        tagForwardM = z;
        tagDistanceM = Math.sqrt(x * x + z * z);
        latestTX = result.getTx();
        tagVisible = true;

        double[] pose = getPose();
        synchronized (targetLock) {
            targetHeadingDegrees = pose[2] - CAMERA_TX_SIGN * TAG_HEADING_GAIN * latestTX;
        }

        return true;
    }

    private boolean switchPipeline(int index) {

        limelight.pipelineSwitch(index);

        long end = System.currentTimeMillis() + PIPELINE_SETTLE_TIMEOUT_MS;

        while (opModeIsActive() && System.currentTimeMillis() < end) {
            LLResult r = limelight.getLatestResult();
            if (r != null
                    && r.getPipelineIndex() == index
                    && r.getStaleness() < MAX_RESULT_STALENESS_MS) {
                return true;
            }
            sleep(20);
        }
        return false;
    }

    private void addLimelightDiagnostics(boolean full) {

        if (full) {
            telemetry.addData("LL connected/running",
                    limelight.isConnected() + " / " + limelight.isRunning());

            LLStatus st = limelight.getStatus();
            if (st != null) {
                telemetry.addData("LL status pipe/type",
                        st.getPipelineIndex() + " / " + st.getPipelineType());
                telemetry.addData("LL fps/temp/cpu", "%.0f / %.0f / %.0f",
                        st.getFps(), st.getTemp(), st.getCpu());
            }
        }

        LLResult r = limelight.getLatestResult();
        telemetry.addData("LL result null", r == null);

        if (r != null) {
            telemetry.addData("LL result pipe", r.getPipelineIndex());
            telemetry.addData("LL valid", r.isValid());
            telemetry.addData("LL staleness ms", r.getStaleness());
            telemetry.addData("LL tx/ty/ta", "%.1f / %.1f / %.2f", r.getTx(), r.getTy(), r.getTa());
            telemetry.addData("LL detector/color/fiducial n",
                    (r.getDetectorResults() == null ? -1 : r.getDetectorResults().size()) + " / "
                            + (r.getColorResults() == null ? -1 : r.getColorResults().size()) + " / "
                            + (r.getFiducialResults() == null ? -1 : r.getFiducialResults().size()));
        }

        telemetry.addData("Why not good", lastReject);
        telemetry.addData("Polls / valid / good", llPolls + " / " + llValidPolls + " / " + llGoodPolls);
        telemetry.addData("Streak / longest", llCurrentStreak + " / " + llLongestStreak);
        telemetry.addData("Max TA seen", "%.2f", llMaxTa);
    }

    private void driveStraight(double inches, double headingDegrees) {
        double angle = Math.toRadians(headingDegrees);
        synchronized (targetLock) {
            targetHeadingDegrees = headingDegrees;
            targetFieldX -= inches * Math.sin(angle);
            targetFieldY += inches * Math.cos(angle);
        }
        maxTurnPower = HOLD_TURN_LIMIT;
        resetPIDs = true;
        waitUntilSettled(moveTimeout(inches), "driveStraight(" + inches + ")");
    }

    private void strafeLeft(double inches, double headingDegrees) {
        double angle = Math.toRadians(headingDegrees);
        synchronized (targetLock) {
            targetHeadingDegrees = headingDegrees;
            targetFieldX -= inches * Math.cos(angle);
            targetFieldY -= inches * Math.sin(angle);
        }
        maxTurnPower = HOLD_TURN_LIMIT;
        resetPIDs = true;
        waitUntilSettled(moveTimeout(inches), "strafeLeft(" + inches + ")");
    }

    private void goTo(double x, double y, double headingDegrees) {
        synchronized (targetLock) {
            targetFieldX = x;
            targetFieldY = y;
            targetHeadingDegrees = headingDegrees;
        }
        maxTurnPower = HOLD_TURN_LIMIT;
        resetPIDs = true;
        waitUntilSettled(GOTO_TIMEOUT_MS, "goTo(" + x + "," + y + ")");
    }

    private void goToTile(double tilesUp, double tilesRight, double headingDegrees) {
        goTo(tilesRight * TILE_IN, tilesUp * TILE_IN, headingDegrees);
    }

    private void turnToAngle(double targetAngleDegrees) {
        synchronized (targetLock) {
            targetHeadingDegrees = targetAngleDegrees;
        }
        maxTurnPower = 0.85;
        resetPIDs = true;
        waitUntilSettled(MOVEMENT_TIMEOUT_MS, "turnToAngle(" + targetAngleDegrees + ")");
    }

    private void holdCurrentPose() {
        double[] pose = getPose();
        synchronized (targetLock) {
            targetFieldX = pose[0];
            targetFieldY = pose[1];
            targetHeadingDegrees = pose[2];
        }
    }

    private void holdPoseFor(long durationMs, double headingDegrees) {
        synchronized (targetLock) {
            targetHeadingDegrees = headingDegrees;
        }
        maxTurnPower = HOLD_TURN_LIMIT;
        long end = System.currentTimeMillis() + durationMs;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            updateTelemetry();
            sleep(20);
        }
    }

    private long moveTimeout(double inches) {
        double extra = Math.max(0, Math.abs(inches) - 28);
        return MOVEMENT_TIMEOUT_MS + (long) (extra * MOVEMENT_TIMEOUT_PER_INCH_MS);
    }

    private boolean waitUntilSettled(long timeoutMs, String name) {
        sleep(30);
        long end = System.currentTimeMillis() + timeoutMs;
        while (opModeIsActive() && System.currentTimeMillis() < end) {

            if (posErrorNow < POSITION_TOLERANCE_IN
                    && Math.abs(headingErrorNowDeg) < HEADING_TOLERANCE_DEG) {
                lastMoveInfo = name + " OK";
                return true;
            }
            updateTelemetry();
            sleep(15);
        }
        moveTimeouts++;
        lastMoveInfo = String.format("%s TIMED OUT (pos err %.1f in, hdg err %.1f deg)",
                name, posErrorNow, headingErrorNowDeg);
        return false;
    }

    private void updateTelemetry() {
        telemetry.addData("Mode", mode);
        telemetry.addData("Pollens collected", pollensCollected);
        telemetry.addData("Scan swept deg", "%.0f", scanSwept);
        telemetry.addData("Camera mode", cameraMode);
        telemetry.addData("Pollen status", pollenStatus);
        telemetry.addData("Intake running", intakeStarted + " (power " + intakeMotor.getPower() + ")");
        telemetry.addData("Last move", lastMoveInfo);
        telemetry.addData("Move timeouts", moveTimeouts);

        telemetry.addData("Target X", "%.2f", targetFieldX);
        telemetry.addData("Actual X", "%.2f", currentXNow);
        telemetry.addData("Target Y", "%.2f", targetFieldY);
        telemetry.addData("Actual Y", "%.2f", currentYNow);
        telemetry.addData("Position Error", "%.2f in", posErrorNow);
        telemetry.addData("Target Heading", "%.1f", targetHeadingDegrees);
        telemetry.addData("Actual Heading", "%.1f", currentHeadingNowDeg);
        telemetry.addData("Heading Error", "%.1f deg", headingErrorNowDeg);

        telemetry.addData("Tag visible/id", tagVisible + " / " + selectedTagID);
        telemetry.addData("Tag fwd/lat/dist (m)", "%.2f / %.3f / %.2f",
                tagForwardM, tagLateralM, tagDistanceM);

        telemetry.addData("Intake Position", "%d / %d",
                intakeMotor.getCurrentPosition(), intakeMotor.getTargetPosition());

        addLimelightDiagnostics(false);
        telemetry.update();
    }

    private double[] readPose() {
        pinpoint.update();
        Pose2D p = pinpoint.getPosition();
        double rawX = p.getX(DistanceUnit.INCH);
        double rawY = p.getY(DistanceUnit.INCH);
        double h = p.getHeading(AngleUnit.DEGREES);

        double fx = SWAP_XY ? rawY : rawX;
        double fy = SWAP_XY ? rawX : rawY;

        double ox = X_SIGN * fx;
        double oy = Y_SIGN * fy;
        double oh = H_SIGN * h;

        double s = Math.toRadians(START_HEADING_DEG);
        double x = START_X + ox * Math.cos(s) - oy * Math.sin(s);
        double y = START_Y + ox * Math.sin(s) + oy * Math.cos(s);

        double heading = START_HEADING_DEG + oh;
        while (heading > 180) heading -= 360;
        while (heading <= -180) heading += 360;

        return new double[]{x, y, heading};
    }

    private double[] getPose() {
        if (controlOwnsPinpoint) {
            return poseSnapshot;
        }
        return readPose();
    }

    private void controlLoop() {
        while (controlRunning && !Thread.currentThread().isInterrupted()) {

            double targetX, targetY, targetHeadingDeg;
            synchronized (targetLock) {
                targetX = targetFieldX;
                targetY = targetFieldY;
                targetHeadingDeg = targetHeadingDegrees;
            }

            if (resetPIDs) {
                drivePID.reset();
                strafePID.reset();
                headingPID.reset();
                resetPIDs = false;
            }

            drivePID.setSetPoint(0);
            strafePID.setSetPoint(0);
            headingPID.setSetPoint(Math.toRadians(targetHeadingDeg));
            drivePID.setOutputRange(0.80);
            strafePID.setOutputRange(0.60);
            headingPID.setOutputRange(maxTurnPower);

            double[] pose = readPose();
            poseSnapshot = pose;

            double currentX = pose[0];
            double currentY = pose[1];
            double headingRadians = Math.toRadians(pose[2]);

            double errorX = targetX - currentX;
            double errorY = targetY - currentY;

            double headingErrorRadians =
                    Math.toRadians(targetHeadingDeg) - headingRadians;
            while (headingErrorRadians > Math.PI) headingErrorRadians -= 2 * Math.PI;
            while (headingErrorRadians < -Math.PI) headingErrorRadians += 2 * Math.PI;

            double forwardError =
                    -errorX * Math.sin(headingRadians) + errorY * Math.cos(headingRadians);
            double leftError =
                    -errorX * Math.cos(headingRadians) - errorY * Math.sin(headingRadians);

            double forwardPower = -drivePID.getComputedOutput(forwardError);
            double leftPower = -strafePID.getComputedOutput(leftError);
            double turnPower = headingPID.getComputedAngleOutput(headingRadians);

            leftPower = applyMinPower(leftPower, leftError, MIN_STRAFE_POWER);
            forwardPower = applyMinPower(forwardPower, forwardError, MIN_DRIVE_POWER);

            if (Math.abs(headingErrorRadians) > MIN_TURN_DEADBAND_RAD
                    && Math.abs(turnPower) < MIN_TURN_POWER) {
                turnPower = Math.signum(turnPower) * MIN_TURN_POWER;
            }

            posErrorNow = Math.hypot(errorX, errorY);
            headingErrorNowDeg = Math.toDegrees(headingErrorRadians);
            currentXNow = currentX;
            currentYNow = currentY;
            currentHeadingNowDeg = Math.toDegrees(headingRadians);

            double lf = forwardPower - leftPower - turnPower;
            double rf = forwardPower + leftPower + turnPower;
            double lb = forwardPower + leftPower - turnPower;
            double rb = forwardPower - leftPower + turnPower;

            double max = Math.max(1.0,
                    Math.max(Math.max(Math.abs(lf), Math.abs(rf)),
                            Math.max(Math.abs(lb), Math.abs(rb))));

            leftFrontDrive.setPower(POWER_SCALE * lf / max);
            rightFrontDrive.setPower(POWER_SCALE * rf / max);
            leftBackDrive.setPower(POWER_SCALE * lb / max);
            rightBackDrive.setPower(POWER_SCALE * rb / max);

            try {
                Thread.sleep(5);
            } catch (InterruptedException e) {
                break;
            }
        }
        stopDriveMotors();
    }

    private double applyMinPower(double power, double error, double minPower) {
        if (Math.abs(error) > MIN_POWER_DEADBAND_IN && Math.abs(power) < minPower) {
            return Math.signum(error) * minPower;
        }
        return power;
    }

    private void stopDriveMotors() {
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
    }

    private void stopMotors() {
        stopDriveMotors();
        intakeMotor.setPower(0);
    }

    private void runIntakeTicks(int ticks, double power) {
        intakeMotor.setTargetPosition(intakeMotor.getCurrentPosition() + ticks);
        intakeMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        intakeMotor.setPower(Math.abs(power));
    }
}