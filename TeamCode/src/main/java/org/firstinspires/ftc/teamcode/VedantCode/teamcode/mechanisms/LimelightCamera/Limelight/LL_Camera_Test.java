package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

@TeleOp(name = "LL Camera Test", group = "Linear OPMODE")
public class LL_Camera_Test extends LinearOpMode {

    private DcMotorEx leftMotor = null;
    private DcMotorEx rightMotor = null;
    private Limelight3A limelight = null;
    private CRServo rightFlywheel = null;

    // ---------------- SETTINGS ----------------
    static final int APRILTAG_PIPELINE = 0;
    // Hive tag ID (-1 = accept any tag)
    static final int TAG_ID = -1;

    // Yaw window that counts as "camera facing the correct direction"
    static final double TAG_ANGLE_MIN_DEG = 40.0;
    static final double TAG_ANGLE_MAX_DEG = 140.0;

    static final boolean REQUIRE_ANGLE_CHECK = true;

    static final boolean INVERT_LEFT = true;
    static final boolean INVERT_RIGHT = false;
    static final boolean INVERT_FLYWHEEL = false;


    static final double NEAR_DIST_IN = 36.0;
    static final double NEAR_POWER = 0.50;
    static final double FAR_DIST_IN = 96.0;
    static final double FAR_POWER = 0.70;

    // How close the flywheel power must be to the required power to say SHOOT
    static final double POWER_TOLERANCE = 0.03;
    // Flywheel must be at least this much to count as "on"
    static final double MIN_FLYWHEEL_POWER = 0.10;
    // Dpad step size for flywheel power
    static final double POWER_STEP = 0.01;
    // ------------------------------------------

    private double flywheelPower = 0.0;
    private boolean flywheelOn = false;
    private boolean prevUp = false;
    private boolean prevDown = false;
    private boolean prevA = false;

    @Override
    public void runOpMode() {

        leftMotor = hardwareMap.get(DcMotorEx.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotorEx.class, "rightMotor");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        rightFlywheel = hardwareMap.get(CRServo.class, "rightFlywheel");

        leftMotor.setDirection(INVERT_LEFT ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        rightMotor.setDirection(INVERT_RIGHT ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        telemetry.addData("Status", "Initialized - camera + flywheel test");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double drive = -gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;

            double leftPower = drive + turn;
            double rightPower = drive - turn;

            double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));
            if (max > 1.0) {
                leftPower /= max;
                rightPower /= max;
            }

            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);

            // ---------- FLYWHEEL (gamepad1: A = on/off) ----------
            if (gamepad1.a) {
                rightFlywheel.setPower(0.5);
            }
            if (gamepad1.b){
                rightFlywheel.setPower(0.0);
            }

            // ---------- CAMERA ----------
            String reason;
            int tagsSeen = 0;
            String ids = "-";
            boolean poseFound = false;
            boolean inRange = false;
            int tagId = -1;
            double yaw = 0.0;
            double distIn = 0.0;
            int pipeline = -1;
            long ageMs = -1;

            boolean connected = limelight.isConnected();
            boolean running = limelight.isRunning();

            LLResult result = limelight.getLatestResult();

            if (result == null) {
                reason = "no result from camera";
            } else {
                pipeline = result.getPipelineIndex();
                ageMs = result.getStaleness();

                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();

                if (tags == null || tags.isEmpty()) {
                    reason = "camera sees no tags";
                } else {
                    tagsSeen = tags.size();
                    ids = "";
                    for (LLResultTypes.FiducialResult t : tags) {
                        ids += t.getFiducialId() + " ";
                    }

                    reason = "tags seen, but not the target tag";

                    for (LLResultTypes.FiducialResult t : tags) {

                        if (TAG_ID >= 0 && t.getFiducialId() != TAG_ID) {
                            continue;
                        }

                        Pose3D pose = t.getTargetPoseCameraSpace();
                        if (pose == null) {
                            reason = "tag seen, but no pose (check tag size)";
                            continue;
                        }

                        poseFound = true;
                        tagId = t.getFiducialId();
                        yaw = pose.getOrientation().getYaw(AngleUnit.DEGREES);

                        // Straight-line distance from camera to tag, in inches
                        Position pos = pose.getPosition();
                        double xIn = DistanceUnit.INCH.fromUnit(pos.unit, pos.x);
                        double yIn = DistanceUnit.INCH.fromUnit(pos.unit, pos.y);
                        double zIn = DistanceUnit.INCH.fromUnit(pos.unit, pos.z);
                        distIn = Math.sqrt(xIn * xIn + yIn * yIn + zIn * zIn);

                        reason = "ok";

                        if (yaw >= TAG_ANGLE_MIN_DEG && yaw <= TAG_ANGLE_MAX_DEG) {
                            inRange = true;
                            break;
                        }
                    }
                }
            }

            // ---------- REQUIRED POWER FROM DISTANCE ----------
            double requiredPower = 0.0;
            if (poseFound) {
                double slope = (FAR_POWER - NEAR_POWER) / (FAR_DIST_IN - NEAR_DIST_IN);
                requiredPower = NEAR_POWER + slope * (distIn - NEAR_DIST_IN);
                requiredPower = Math.max(0.0, Math.min(1.0, requiredPower));
            }

            // ---------- SHOOT DECISION ----------
            double powerError = rightFlywheel.getPower() - requiredPower; // negative = too low
            String shootStatus;
            String shootNote;

            if (!poseFound) {
                shootStatus = "DON'T SHOOT";
                shootNote = "no tag";
            } else if (REQUIRE_ANGLE_CHECK && !inRange) {
                shootStatus = "DON'T SHOOT";
                shootNote = "wrong angle";
            } else if (!flywheelOn || rightFlywheel.getPower() < MIN_FLYWHEEL_POWER) {
                shootStatus = "DON'T SHOOT";
                shootNote = "flywheel off";
            } else if (powerError < -POWER_TOLERANCE) {
                shootStatus = "DON'T SHOOT";
                shootNote = "power too LOW";
            } else if (powerError > POWER_TOLERANCE) {
                shootStatus = "DON'T SHOOT";
                shootNote = "power too HIGH";
            } else {
                shootStatus = "SHOOT";
                shootNote = "power + angle OK";
            }

            // ---------- TELEMETRY ----------
            telemetry.addData(">>> ", shootStatus + "  (" + shootNote + ")");
            telemetry.addData("Distance (in)", poseFound ? String.format("%.1f", distIn) : "--");
            telemetry.addData("Yaw (deg)", poseFound ? String.format("%.1f", yaw) : "--");
            telemetry.addData("Required Power", poseFound ? String.format("%.2f", requiredPower) : "--");
            telemetry.addData("Flywheel Power", String.format("%.2f", rightFlywheel.getPower())
                    + (flywheelOn ? "  (ON)" : "  (OFF, set " + String.format("%.2f", flywheelPower) + ")"));
            telemetry.addData("Tag ID / Seen", (poseFound ? String.valueOf(tagId) : "--")
                    + " / " + tagsSeen + " [" + ids + "]");
            telemetry.addData("Why", reason);
            telemetry.addData("Camera", (connected ? "connected" : "NOT CONNECTED")
                    + ", " + (running ? "running" : "NOT RUNNING")
                    + ", pipe " + pipeline + ", " + ageMs + "ms");
            LLStatus status = limelight.getStatus();
            if (status != null) {
                telemetry.addData("Camera Reports", "pipe %d, type %s, %d fps",
                        status.getPipelineIndex(), status.getPipelineType(), (int) status.getFps());
            } else {
                telemetry.addData("Camera Reports", "NO STATUS RECEIVED");
            }
            telemetry.update();
        }

        leftMotor.setPower(0.0);
        rightMotor.setPower(0.0);
        rightFlywheel.setPower(0.0);
        limelight.stop();
    }
}