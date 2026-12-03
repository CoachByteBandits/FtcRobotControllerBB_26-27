package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

@TeleOp(name = "TeleOP with LL", group = "Linear OPMODE")
public class DT_With_LL extends LinearOpMode {

    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime steadyTimer = new ElapsedTime();

    private DcMotorEx leftFrontDrive = null;
    private DcMotorEx leftBackDrive = null;
    private DcMotorEx rightFrontDrive = null;
    private DcMotorEx rightBackDrive = null;
    private DcMotorEx intakeMotor = null;

    private CRServo leftFlower = null;
    private CRServo rightFlower = null;
    private Servo shooterGate = null;

    // RGB pod for shooter motor power / flywheel status (unchanged)
    private Servo rgb = null;
    // RGB pod for camera + power shoot indicator
    private Servo rgbCAM = null;

    private DcMotorEx shooter = null;

    private Limelight3A limelight = null;

    private boolean autoShooterOn = false;
    private boolean previousY = false;

    private boolean triggerMode = false;
    private boolean previousRightStick = false;

    static final double TICKS_PER_REV = 537.7;
    static final double MAX_RPM = 312.0;
    static final double MAX_TICKS_PER_SEC = (MAX_RPM * TICKS_PER_REV) / 60.0;

    static final double CYAN = 0.56;
    static final double GREEN = 0.50;
    static final double RED = 0.277;    // goBILDA RGB indicator red
    static final double YELLOW = 0.388; // goBILDA RGB indicator yellow

    static final double Y_MODE_MAX_POWER = 0.60;
    static final double AUTO_SPEED_POWER = 0.60;
    static final double FAR_SPEED_POWER = 0.60;
    static final double SPEED_REDUCTION = 0.10;

    static final double TRIGGER_MODE_MAX_POWER = 1.0;

    static final double TRIGGER_DEADBAND = 0.05;

    static final double STEADY_FRACTION = 0.03;
    static final double STEADY_TIME_SEC = 0.30;
    static final double MIN_READY_FRACTION = 0.10;

    // ---------------- LIMELIGHT SETTINGS ----------------
    static final int APRILTAG_PIPELINE = 0;
    // Hive tag ID (-1 = accept any tag)
    static final int TAG_ID = -1;

    // Yaw window that counts as "camera facing the correct direction"
    static final double TAG_ANGLE_MIN_DEG = 40.0;
    static final double TAG_ANGLE_MAX_DEG = 140.0;
    // Set to false to ignore the yaw check (useful if the yaw window is wrong)
    static final boolean REQUIRE_ANGLE_CHECK = true;

    // ---- REQUIRED POWER CALIBRATION (TUNE ON THE FIELD) ----
    // Power that scores from a NEAR distance and a FAR distance (camera to tag, inches).
    // Required power is a straight line between them.
    // NOTE: in Y / Bumpers mode the robot can only output 0.60 (Y or left bumper)
    // or 0.50 (with right bumper held), so these defaults match those two values.
    static final double NEAR_DIST_IN = 36.0;
    static final double NEAR_POWER = 0.50;
    static final double FAR_DIST_IN = 96.0;
    static final double FAR_POWER = 0.60;

    // How close the shooter power must be to the required power to say SHOOT
    static final double POWER_TOLERANCE = 0.03;
    // Shooter must be at least this much to count as "on"
    static final double MIN_SHOOTER_POWER = 0.10;
    // ----------------------------------------------------

    private double previousVelocity = 0.0;

    // Latest camera data
    private boolean tagVisible = false;
    private boolean tagInAngleRange = false;
    private double tagYaw = 0.0;
    private double tagDistIn = 0.0;
    private int tagIdSeen = -1;
    private int tagsSeen = 0;
    private String tagIds = "-";
    private String llReason = "not updated yet";
    private boolean llConnected = false;
    private boolean llRunning = false;
    private int llPipeline = -1;
    private long llAgeMs = -1;

    @Override
    public void runOpMode() {

        leftFrontDrive = hardwareMap.get(DcMotorEx.class, "leftFrontDrive");
        leftBackDrive = hardwareMap.get(DcMotorEx.class, "leftBackDrive");
        rightFrontDrive = hardwareMap.get(DcMotorEx.class, "rightFrontDrive");
        rightBackDrive = hardwareMap.get(DcMotorEx.class, "rightBackDrive");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        leftFlower = hardwareMap.get(CRServo.class, "leftFlower");
        rightFlower = hardwareMap.get(CRServo.class, "rightFlower");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooterGate = hardwareMap.get(Servo.class, "shooterGate");
        rgb = hardwareMap.get(Servo.class, "rgbFW");
        rgbCAM = hardwareMap.get(Servo.class, "rgbCAM");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        leftFrontDrive.setDirection(DcMotorEx.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotorEx.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotorEx.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotorEx.Direction.FORWARD);

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFlower.setDirection(CRServo.Direction.FORWARD);
        rightFlower.setDirection(CRServo.Direction.REVERSE);

        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooterGate.setDirection(Servo.Direction.FORWARD);

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterGate.setPosition(0.0);
        rgb.setPosition(CYAN);
        rgbCAM.setPosition(RED);

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {

            double max;

            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;

            double leftFrontPower = axial + lateral + yaw;
            double rightFrontPower = axial - lateral - yaw;
            double leftBackPower = axial - lateral + yaw;
            double rightBackPower = axial + lateral - yaw;

            max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));

            if (max > 1.0) {
                leftFrontPower /= max;
                rightFrontPower /= max;
                leftBackPower /= max;
                rightBackPower /= max;
            }

            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            leftBackDrive.setPower(leftBackPower);
            rightBackDrive.setPower(rightBackPower);

            if (gamepad2.a) {
                intakeMotor.setPower(1.0);
            } else if (gamepad2.b) {
                intakeMotor.setPower(-1.0);
            } else if (gamepad2.x) {
                intakeMotor.setPower(0.0);
            }

            if (gamepad2.dpad_down) {
                leftFlower.setPower(1.0);
                rightFlower.setPower(1.0);
            } else if (gamepad2.dpad_up) {
                leftFlower.setPower(-1.0);
                rightFlower.setPower(-1.0);
            } else {
                leftFlower.setPower(0.0);
                rightFlower.setPower(0.0);
            }

            if (gamepad2.right_stick_button && !previousRightStick) {
                triggerMode = !triggerMode;
                autoShooterOn = false;
            }

            previousRightStick = gamepad2.right_stick_button;

            double shooterPower = 0.0;
            boolean shooterRunning = false;

            if (triggerMode) {

                shooterPower = gamepad2.right_trigger - gamepad2.left_trigger;
                shooterRunning = Math.abs(shooterPower) > TRIGGER_DEADBAND;

            }

            else {

                if (gamepad2.y && !previousY) {
                    autoShooterOn = !autoShooterOn;
                }

                if (gamepad2.left_bumper) {
                    shooterPower = FAR_SPEED_POWER;
                    shooterRunning = true;

                } else if (autoShooterOn) {

                    // Normal shot
                    shooterPower = AUTO_SPEED_POWER;
                    shooterRunning = true;
                }

                if (shooterRunning && gamepad2.right_bumper) {
                    shooterPower = Math.max(0.0, shooterPower - SPEED_REDUCTION);
                }
            }

            double modeMax = triggerMode ? TRIGGER_MODE_MAX_POWER : Y_MODE_MAX_POWER;

            shooterPower = Math.max(-modeMax, Math.min(modeMax, shooterPower));

            previousY = gamepad2.y;

            if (shooterRunning) {
                shooter.setPower(shooterPower);
            } else {
                shooter.setPower(0.0);
            }

            // SHOOTER SPEED
            double shooterVelocity = Math.abs(shooter.getVelocity());

            double shooterRPM = (shooterVelocity / TICKS_PER_REV) * 60.0;

            if (!shooterRunning) {

                steadyTimer.reset();
                previousVelocity = shooterVelocity;

            } else {

                if (Math.abs(shooterVelocity - previousVelocity) > STEADY_FRACTION * Math.max(shooterVelocity, 1.0)) {

                    steadyTimer.reset();
                }

                previousVelocity = shooterVelocity;
            }

            boolean steady =
                    steadyTimer.seconds() > STEADY_TIME_SEC && shooterVelocity > MIN_READY_FRACTION * MAX_TICKS_PER_SEC;

            updateAprilTag();

            // rgbFW: shooter power / flywheel status (unchanged)
            String shooterStatus;

            if (tagInAngleRange) {

                rgb.setPosition(GREEN);
                shooterStatus = "APRILTAG " + TAG_ANGLE_MIN_DEG + "-" + TAG_ANGLE_MAX_DEG + " DEG - GREEN";

            } else if (!shooterRunning) {

                rgb.setPosition(CYAN);
                shooterStatus = "OFF - CYAN";

            } else if (steady) {
                rgb.setPosition(GREEN);
                shooterStatus = "READY - GREEN";

            } else {
                rgb.setPosition(CYAN);
                shooterStatus = "ACCELERATING - CYAN";
            }

            // ---------- REQUIRED POWER FROM DISTANCE ----------
            double requiredPower = 0.0;
            if (tagVisible) {
                double slope = (FAR_POWER - NEAR_POWER) / (FAR_DIST_IN - NEAR_DIST_IN);
                requiredPower = NEAR_POWER + slope * (tagDistIn - NEAR_DIST_IN);
                requiredPower = Math.max(0.0, Math.min(1.0, requiredPower));
            }

            // ---------- SHOOT DECISION ----------
            boolean angleOk = !REQUIRE_ANGLE_CHECK || tagInAngleRange;
            boolean cameraReady = tagVisible && angleOk;

            double powerError = shooterPower - requiredPower; // negative = too low
            boolean readyToShoot = false;
            String shootNote;

            if (!tagVisible) {
                shootNote = "no tag";
            } else if (!angleOk) {
                shootNote = "wrong angle";
            } else if (!shooterRunning || shooterPower < MIN_SHOOTER_POWER) {
                shootNote = "shooter off";
            } else if (powerError < -POWER_TOLERANCE) {
                shootNote = "power too LOW";
            } else if (powerError > POWER_TOLERANCE) {
                shootNote = "power too HIGH";
            } else if (!steady) {
                shootNote = "flywheel still speeding up";
            } else {
                readyToShoot = true;
                shootNote = "power + angle OK";
            }

            // rgbCAM: GREEN = shoot, YELLOW = camera angle OK only, RED = otherwise
            if (readyToShoot) {
                rgbCAM.setPosition(GREEN);
            } else if (cameraReady) {
                rgbCAM.setPosition(YELLOW);
            } else {
                rgbCAM.setPosition(RED);
            }

            if (gamepad2.dpad_left) {
                shooterGate.setPosition(0.2);
            } else {
                shooterGate.setPosition(0.0);
            }

            // ---------- TELEMETRY ----------
            telemetry.addData(">>> ", (readyToShoot ? "SHOOT" : "DON'T SHOOT") + "  (" + shootNote + ")");
            telemetry.addData("Distance (in)", tagVisible ? String.format("%.1f", tagDistIn) : "--");
            telemetry.addData("Yaw (deg)", tagVisible ? String.format("%.1f", tagYaw) : "--");
            telemetry.addData("Required Power", tagVisible ? String.format("%.2f", requiredPower) : "--");
            telemetry.addData("Shooter Power", String.format("%.2f", shooterRunning ? shooterPower : 0.0));
            telemetry.addData("Shooter RPM", String.format("%.0f", shooterRPM));
            telemetry.addData("Shooter Mode", triggerMode ? "TRIGGERS" : "Y / BUMPERS");
            telemetry.addData("Shooter Status", shooterStatus);
            telemetry.addData("Tag ID / Seen", (tagVisible ? String.valueOf(tagIdSeen) : "--")
                    + " / " + tagsSeen + " [" + tagIds + "]");
            telemetry.addData("Why", llReason);
            telemetry.addData("Camera", (llConnected ? "connected" : "NOT CONNECTED")
                    + ", " + (llRunning ? "running" : "NOT RUNNING")
                    + ", pipe " + llPipeline + ", " + llAgeMs + "ms");
            LLStatus status = limelight.getStatus();
            if (status != null) {
                telemetry.addData("Camera Reports", "pipe %d, type %s, %d fps",
                        status.getPipelineIndex(), status.getPipelineType(), (int) status.getFps());
            } else {
                telemetry.addData("Camera Reports", "NO STATUS RECEIVED");
            }
            telemetry.update();
        }

        limelight.stop();
    }

    private void updateAprilTag() {

        tagVisible = false;
        tagInAngleRange = false;
        tagsSeen = 0;
        tagIds = "-";
        tagYaw = 0.0;
        tagDistIn = 0.0;
        llPipeline = -1;
        llAgeMs = -1;

        llConnected = limelight.isConnected();
        llRunning = limelight.isRunning();

        LLResult result = limelight.getLatestResult();

        if (result == null) {
            llReason = "no result from camera";
            return;
        }

        llPipeline = result.getPipelineIndex();
        llAgeMs = result.getStaleness();

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {
            llReason = "camera sees no tags";
            return;
        }

        tagsSeen = tags.size();
        tagIds = "";
        for (LLResultTypes.FiducialResult t : tags) {
            tagIds += t.getFiducialId() + " ";
        }

        llReason = "tags seen, but not the target tag";

        for (LLResultTypes.FiducialResult t : tags) {

            if (TAG_ID >= 0 && t.getFiducialId() != TAG_ID) {
                continue;
            }

            Pose3D pose = t.getTargetPoseCameraSpace();
            if (pose == null) {
                llReason = "tag seen, but no pose (check tag size)";
                continue;
            }

            tagVisible = true;
            tagIdSeen = t.getFiducialId();
            tagYaw = pose.getOrientation().getYaw(AngleUnit.DEGREES);

            // Straight-line distance from camera to tag, in inches
            Position pos = pose.getPosition();
            double xIn = DistanceUnit.INCH.fromUnit(pos.unit, pos.x);
            double yIn = DistanceUnit.INCH.fromUnit(pos.unit, pos.y);
            double zIn = DistanceUnit.INCH.fromUnit(pos.unit, pos.z);
            tagDistIn = Math.sqrt(xIn * xIn + yIn * yIn + zIn * zIn);

            llReason = "ok";

            if (tagYaw >= TAG_ANGLE_MIN_DEG && tagYaw <= TAG_ANGLE_MAX_DEG) {
                tagInAngleRange = true;
                return;
            }
        }
    }
}