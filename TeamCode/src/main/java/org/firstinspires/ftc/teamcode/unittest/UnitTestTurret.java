package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * Turret unit test. Point the turret roughly forward before homing.
 *
 *   GUIDE or BACK        = home the turret (search, back off, final approach)
 *   X                    = zeroHere(): "the turret is on the magnet right now" (line it up by hand first)
 *   right / left bumper  = nudge +5 / -5 degrees (one nudge per press)
 *   A                    = straight ahead (0 degrees)
 *
 * WHAT TO CHECK
 *   1. Homing finds the magnet and "Turret Homed" turns true. During the search it should
 *      go RIGHT first (seen from above). If it goes left, positive power is backwards:
 *      flip the motor direction in TurretSubsystem.
 *   2. After homing, press A. The turret should point exactly straight ahead.
 *      If it is off, change HOME_ANGLE_DEG by that many degrees.
 *   3. Home three times from different starting positions, pressing A each time.
 *      It should land in the same place every time.
 *   4. Right bumper moves the turret RIGHT. It stops at MAX_ANGLE_DEG / MIN_ANGLE_DEG
 *      and no cable gets tight at either end.
 */
@Disabled
@TeleOp(name = "TurretTest UT", group = "Unit Test")
public class UnitTestTurret extends LinearOpMode {

    private static final double NUDGE_DEG = 5.0;

    @Override
    public void runOpMode() {

        TurretSubsystem turret = new TurretSubsystem(hardwareMap);

        boolean prevHome = false, prevDpadDown = false, prevDpadUp = false;
        boolean prevRightBumper = false, prevLeftBumper = false;
        String lastHoming = "not run yet";

        telemetry.addLine("Turret Test Ready");
        telemetry.addLine("After START: GUIDE or BACK homes the turret.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean homeButton = gamepad2.guide;// || gamepad1.back;

            // One press = one action.
            if (homeButton && !prevHome) {
                lastHoming = turret.home(this) ? "SUCCESS" : "FAILED";   // blocks until found or timed out
            }
            if (gamepad2.dpad_down && !prevDpadDown) {
                turret.zeroHere();
            }
            if (gamepad2.right_bumper && !prevRightBumper) {
                turret.nudge(NUDGE_DEG);
            }
            if (gamepad2.left_bumper && !prevLeftBumper) {
                turret.nudge(-NUDGE_DEG);
            }
            if (gamepad2.dpad_up && !prevDpadUp) {
                turret.setTargetAngle(0);
            }

            prevHome = homeButton;
            prevDpadDown = gamepad2.dpad_down;
            prevDpadUp = gamepad2.dpad_up;
            prevRightBumper = gamepad2.right_bumper;
            prevLeftBumper = gamepad2.left_bumper;

            // Does nothing until the turret is homed, so this is safe to call every loop.
            turret.holdTargetAngle();

            if (!turret.isHomed()) {
                telemetry.addLine("NOT HOMED - press GUIDE or BACK");
            }
            telemetry.addData("Last Homing", lastHoming);
            turret.addTelemetry(telemetry);
            telemetry.addData("Turret Ticks", turret.getCurrentTicks());
            telemetry.addData("At Target Angle", turret.isAtTargetAngle());
            telemetry.addData("At Limit", turret.isAtLimit());
            telemetry.update();
        }

        turret.stop();
    }
}


