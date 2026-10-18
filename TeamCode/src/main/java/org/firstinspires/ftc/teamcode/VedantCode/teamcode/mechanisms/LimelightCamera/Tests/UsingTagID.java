package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

//import org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.HiveTiltDetector;
@Autonomous(name = "Limelight Auto")
public class UsingTagID extends LinearOpMode {

    private LimelightCamera limelightCamera;
   // private HiveTiltDetector hive;
    private DcMotor leftMotor;
    private DcMotor rightMotor;
    private boolean allianceLocked = false;
    private boolean blueAlliance = false;
    private boolean redAlliance = false;

    // ---- turning (centering on a target) ----
    private static final double KP_TURN = 0.015;
    private static final double TURN_TOLERANCE_DEG = 1.5;
    private static final double MIN_TURN_POWER = 0.05;
    private static final double MAX_TURN_POWER = 0.7;

    // ---- hive distance control (via the 17 degree elevation angle) ----
    private static final double KP_ANGLE = 0.3;  //og- 0.03
    private static final double MAX_DRIVE_POWER = 0.5;
    private static final double MIN_DRIVE_POWER = 0.08;

    private static final double SEARCH_POWER = 0.4;

    // ---- color approach ----
    private static final double COLOR_DRIVE_POWER = 0.3;
    private static final double COLOR_KP_TURN = 0.02;
    private static final double COLOR_ARRIVED_AREA = 15.0;

    //private HiveTiltDetector.Alliance alliance = HiveTiltDetector.Alliance.BLUE;

    @Override
    public void runOpMode() {
        limelightCamera = new LimelightCamera(hardwareMap);

        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        leftMotor.setDirection(DcMotor.Direction.FORWARD);
        rightMotor.setDirection(DcMotor.Direction.REVERSE);
        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);



        //hive = new HiveTiltDetector(limelightCamera, alliance);
        limelightCamera.start();

        waitForStart();
        while (opModeIsActive()) {
            limelightCamera.updateAll();
            if (!allianceLocked && limelightCamera.hasTarget()) {

                int tagId = limelightCamera.getTagID();

                if (isBlueTag(tagId)) {
                    blueAlliance = true;
                    redAlliance = false;
                    allianceLocked = true;
                } else if (isRedTag(tagId)) {
                    redAlliance = true;
                    blueAlliance = false;
                    allianceLocked = true;
                }
            }
            boolean validAllianceTarget = false;

            if (blueAlliance) {
                validAllianceTarget = limelightCamera.seesBlueScoring() || limelightCamera.seesBlueAudience();
            }
            else if (redAlliance) {
                validAllianceTarget = limelightCamera.seesRedScoring() || limelightCamera.seesRedAudience();
            }
            if (validAllianceTarget) {
                alignToHive();
            }
            else {
                searchSpin();
            }
            telemetry.addData("Alliance Locked", allianceLocked);

            if (blueAlliance)
                telemetry.addLine("BLUE");

            if (redAlliance)
                telemetry.addLine("RED");
            telemetry.update();
        }
        stopDrive();
        limelightCamera.stop();
    }

//BEHAVIORS
    private void alignToHive() {

        if (!limelightCamera.hasTarget()) {
            searchSpin();
            return;
        }

        double tx = limelightCamera.getTx();
        double ty = limelightCamera.getTy();

        telemetry.addData("TX", tx);
        telemetry.addData("TY", ty);

        // center on tag first
        double turnPower = 0;

        if (Math.abs(tx) > 2.0) {

            turnPower = tx * 0.015;

            if (turnPower > 0) {
                turnPower += 0.05;
            } else {
                turnPower -= 0.05;
            }

            turnPower = Math.max(-0.4, Math.min(0.4, turnPower)
            );
        }

        double MIN_TY = 15.0;
        double MAX_TY = 20.0;

        double drivePower = 0;

        if (ty < MIN_TY) {
            drivePower = 0.20;
        }
        else if (ty > MAX_TY) {
            drivePower = -0.20;
        }
        else {
            drivePower = 0;
        }

        setDrive(drivePower, turnPower);

        telemetry.addData("Current TY", "%.1f", ty);
        telemetry.addData("In Window", ty >= 15.0 && ty <= 20.0);

        if (Math.abs(tx) < 2.0 && ty >= 15.0 && ty <= 20.0) {

            stopDrive();

            telemetry.addLine("READY TO SCORE");
        }
    }

    private void approachColor() {
        double tx = limelightCamera.getColorTx();
        double ta = limelightCamera.getColorArea();

        telemetry.addData("Color distance (in)", "%.2f", limelightCamera.getColorDistanceInches());
        telemetry.addData("Color TX", "%.1f", tx);
        telemetry.addData("Color Area", "%.1f", ta);

        if (ta > COLOR_ARRIVED_AREA) {
            stopDrive();
            telemetry.addData("Approach", "ARRIVED");
            return;
        }

        setDrive(COLOR_DRIVE_POWER, tx * COLOR_KP_TURN);
    }

    private void searchSpin() {
        leftMotor.setPower(SEARCH_POWER);
        rightMotor.setPower(-SEARCH_POWER);
    }

    // ---------------- helpers ----------------

    private double turnFromError(double errorDeg) {
        if (Math.abs(errorDeg) <= TURN_TOLERANCE_DEG)
            return 0.0;
        double turn = errorDeg * KP_TURN;
        turn += Math.signum(turn) * MIN_TURN_POWER;
        return Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, turn));
    }

    private double clampWithMin(double value, double min, double max) {
        double sign = Math.signum(value);
        double mag = Math.abs(value);
        mag = Math.max(min, Math.min(max, mag));
        return sign * mag;
    }

    private void setDrive(double drive, double turn) {
        double left = drive + turn;
        double right = drive - turn;

        double max = Math.max(Math.abs(left), Math.abs(right));
        if (max > 1.0) {
            left /= max;
            right /= max;
        }

        leftMotor.setPower(left);
        rightMotor.setPower(right);
    }

    private void stopDrive() {
        leftMotor.setPower(0);
        rightMotor.setPower(0);
    }
    private boolean isBlueTag(int id) {
        return id >= 38 && id <= 45;
    }

    private boolean isRedTag(int id) {
        return id >= 30 && id <= 37;
    }
}