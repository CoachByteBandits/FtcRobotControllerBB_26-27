package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;

@TeleOp(name = "Auto Flywheel Distance", group = "Test")
public class AutoFlywheelDistance extends LinearOpMode {

    private LimelightSubsystem vision;

    private DcMotorEx turretFW;
    private DcMotorEx turretTrans;

    private static final char ALLIANCE = 'R';

    private static final double MAX_VELOCITY = 2700.0;
    private static final double DEFAULT_VELOCITY = 0.0;

    private static final double[] DISTANCES = {24.0, 48.0, 72.0, 96.0, 120.0};
    private static final double[] VELOCITIES = {1550.0, 1800.0, 2050.0, 2320.0, 2600.0};

    private double targetVelocity = 0.0;
    private double distanceInches = 0.0;
    private int detectedTagId = -1;
    private boolean targetVisible = false;

    @Override
    public void runOpMode() {

        vision = new LimelightSubsystem(hardwareMap, "limelight");

        turretFW = hardwareMap.get(DcMotorEx.class, "turretFW");
        turretTrans = hardwareMap.get(DcMotorEx.class, "turretTrans");

        turretFW.setDirection(DcMotorSimple.Direction.FORWARD);
        turretTrans.setDirection(DcMotorSimple.Direction.REVERSE);

        turretFW.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretTrans.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turretFW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turretTrans.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        turretFW.setVelocityPIDFCoefficients(1.5, 0.0, 0.0, 11.7);

        vision.setPipeline(LimelightSubsystem.PIPELINE_APRILTAG);
        vision.start();

        telemetry.addLine("Auto Flywheel Ready");
        telemetry.addLine("Hold RT to spin flywheels");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            vision.update();

            targetVisible = false;
            detectedTagId = -1;

            if (vision.hasValidTarget()) {

                for (LLResultTypes.FiducialResult tag : vision.getFiducialResults()) {

                    int id = tag.getFiducialId();

                    if (!isAllianceTag(id)) {
                        continue;
                    }

                    Pose3D pose = tag.getTargetPoseCameraSpace();

                    if (pose == null) {
                        continue;
                    }

                    double x = pose.getPosition().x;
                    double y = pose.getPosition().y;
                    double z = pose.getPosition().z;

                    double distanceMeters = Math.sqrt(x * x + y * y + z * z);
                    double calculatedDistance = distanceMeters * 39.3701;

                    if (!Double.isFinite(calculatedDistance) || calculatedDistance <= 0.0) {
                        continue;
                    }

                    distanceInches = calculatedDistance;
                    detectedTagId = id;
                    targetVisible = true;

                    break;
                }
            }

            if (gamepad1.right_trigger > 0.2) {

                if (targetVisible) {
                    targetVelocity = calculateVelocity(distanceInches);
                } else {
                    targetVelocity = DEFAULT_VELOCITY;
                }

                turretFW.setVelocity(targetVelocity);
                turretTrans.setVelocity(targetVelocity);

            } else {

                targetVelocity = 0.0;

                turretFW.setVelocity(0.0);
                turretTrans.setVelocity(0.0);
            }

            telemetry.addData("Alliance", ALLIANCE);
            telemetry.addData("Target Visible", targetVisible);
            telemetry.addData("AprilTag ID", detectedTagId);
            telemetry.addData("Distance (in)", "%.2f", distanceInches);
            telemetry.addData("Target Velocity", "%.0f TPS", targetVelocity);
            telemetry.addData("Flywheel Velocity", "%.0f TPS", turretFW.getVelocity());
            telemetry.addData("Transfer Velocity", "%.0f TPS", turretTrans.getVelocity());

            telemetry.update();
        }

        turretFW.setVelocity(0.0);
        turretTrans.setVelocity(0.0);

        vision.stop();
    }

    private boolean isAllianceTag(int id) {

        if (ALLIANCE == 'R') {
            return id >= 30 && id <= 37;
        }

        if (ALLIANCE == 'B') {
            return id >= 38 && id <= 45;
        }

        return false;
    }

    private double calculateVelocity(double distance) {

        if (distance <= DISTANCES[0]) {
            return VELOCITIES[0];
        }

        int last = DISTANCES.length - 1;

        if (distance >= DISTANCES[last]) {
            return VELOCITIES[last];
        }

        for (int i = 0; i < last; i++) {

            if (distance >= DISTANCES[i] && distance <= DISTANCES[i + 1]) {

                double ratio = (distance - DISTANCES[i]) / (DISTANCES[i + 1] - DISTANCES[i]);
                double velocity = VELOCITIES[i] + ratio * (VELOCITIES[i + 1] - VELOCITIES[i]);

                return Range.clip(velocity, 0.0, MAX_VELOCITY);
            }
        }

        return 0.0;
    }
}