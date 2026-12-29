
package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * TeleOp that tests ONLY the turret and Limelight auto-tracking.
 * Nothing else on the robot is used: no drive, shooter, intake, flower or feeder.
 * Only "turret", "turretFrontLimit", "turretRearLimit" and "limelight" must be in the configuration.
 *
 * INIT (before START)
 *   gamepad1 Y            = change alliance (BLUE <-> RED)
 *   gamepad1 right bumper = lock the alliance in (START also locks it in)
 *   Point the turret roughly forward. THE TURRET HOMES AS SOON AS START IS PRESSED.
 *
 * GAMEPAD 2 - operator (same buttons as the operator control table)
 *   A (hold)             = Limelight auto-tracking. Released: turret holds the angle it is at.
 *   right / left bumper  = turn the turret 5 degrees right / left (when not tracking)
 *   dpad up              = straight ahead (0 degrees)
 *   dpad down            = zeroHere(): "the turret is on the front magnet right now"
 *   GUIDE or BACK        = home the turret again
 *
 * WHAT TO CHECK
 *   1. Homing: the turret finds the front magnet and "Turret Homed" turns true.
 *   2. Put our alliance's AprilTag a little to one side and hold A.
 *      The turret must turn TOWARD the tag and "Turret On Target" must turn true.
 *      If it turns AWAY from the tag, change AIM_SIGN in ByteBanditsConstants.
 *   3. Move the tag slowly side to side while holding A. The turret follows it.
 *      It wobbles or overshoots: lower KP_AIM. It stops short of the tag: raise MIN_AIM_POWER.
 *   4. Hide the tag while holding A. The turret stops and does not wander.
 *   5. Move the tag far to one side. The turret stops at +/-90 degrees and
 *      "TURRET AT LIMIT" shows. It must never reach the rear magnet.
 *   6. Release A. The turret stays where it is pointing.
 *
 * The tag must already be in the camera's view when A is pressed. The turret does not
 * search for a tag it cannot see.
 */
@Disabled
@TeleOp(name = "Test Turret Tracking", group = "Test")
public class TestTeleOpTurretTracking extends LinearOpMode {

    private static final double NUDGE_DEG = 5.0;

    @Override
    public void runOpMode() {

        // ---------------- INIT ----------------
        TurretSubsystem turret = new TurretSubsystem(hardwareMap);
        LimelightSubsystem vision = new LimelightSubsystem(hardwareMap, LIMELIGHT);
        vision.start();

        char alliance = chooseAlliance();

        waitForStart();
        if (isStopRequested()) {
            vision.stop();
            return;
        }

        // ---------------- RUN ----------------
        String lastHoming = turret.home(this) ? "SUCCESS" : "FAILED";   // blocks until found or timed out

        // Last loop's buttons, so one press = one action.
        boolean prevHome = false, prevUp = false, prevDown = false;
        boolean prevRightBumper = false, prevLeftBumper = false;

        while (opModeIsActive()) {

            // ----- HOMING -----
            boolean homeButton = gamepad2.guide || gamepad2.back;
            if (homeButton && !prevHome) {
                lastHoming = turret.home(this) ? "SUCCESS" : "FAILED";
            }
            if (gamepad2.dpad_down && !prevDown) {
                turret.zeroHere();
                lastHoming = "zeroHere()";
            }

            // ----- LIMELIGHT -----
            // Read the camera every loop so the telemetry is live even when not tracking.
            vision.update();
            boolean tagVisible = vision.hasValidTarget() && vision.hasMyAllianceTags(alliance);
            double tx = tagVisible ? vision.getTx() : 0.0;   // horizontal offset in degrees

            // ----- TURRET -----
            boolean tracking = gamepad2.a;
            if (tracking) {
                turret.autoAim(tagVisible, tx);
            } else {
                if (gamepad2.right_bumper && !prevRightBumper) turret.nudge(NUDGE_DEG);
                if (gamepad2.left_bumper && !prevLeftBumper)   turret.nudge(-NUDGE_DEG);
                if (gamepad2.dpad_up && !prevUp)               turret.setTargetAngle(0);
                turret.holdTargetAngle();
            }

            // ----- REMEMBER BUTTONS -----
            prevHome = homeButton;
            prevUp = gamepad2.dpad_up;
            prevDown = gamepad2.dpad_down;
            prevRightBumper = gamepad2.right_bumper;
            prevLeftBumper = gamepad2.left_bumper;

            // ----- TELEMETRY -----
            telemetry.addData("Alliance", allianceName(alliance));
            telemetry.addData("Last Homing", lastHoming);
            if (!turret.isHomed()) {
                telemetry.addLine("TURRET NOT HOMED - press GUIDE or BACK (gamepad2)");
            }
            telemetry.addData("Tracking (hold A)", tracking ? "ON" : "off");
            telemetry.addData("Our Tag Visible", tagVisible);
            telemetry.addData("tx (deg)", "%.1f", tx);
            if (turret.isAtLimit()) {
                telemetry.addLine("TURRET AT LIMIT - move the tag back toward the front");
            }
            turret.addTelemetry(telemetry);
            vision.addTelemetry(telemetry);
            telemetry.update();
        }

        turret.stop();
        vision.stop();
    }

    /** Init-time alliance picker: Y changes it, right bumper (or START) locks it in. */
    private char chooseAlliance() {
        char alliance = DEFAULT_ALLIANCE;
        boolean prevY = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.y && !prevY) {
                alliance = (alliance == RED_ALLIANCE) ? BLUE_ALLIANCE : RED_ALLIANCE;
            }
            prevY = gamepad1.y;
            if (gamepad1.right_bumper) break;

            telemetry.addData("Alliance", allianceName(alliance));
            telemetry.addLine("gamepad1 Y = change alliance");
            telemetry.addLine("gamepad1 RIGHT BUMPER = lock in");
            telemetry.addLine("Point the turret forward. It homes when START is pressed.");
            telemetry.update();
        }
        return alliance;
    }

    private static String allianceName(char alliance) {
        return alliance == RED_ALLIANCE ? "RED" : "BLUE";
    }
}

