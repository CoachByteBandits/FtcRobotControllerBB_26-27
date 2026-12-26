package org.firstinspires.ftc.teamcode.test;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * EXAMPLE TeleOp built on Robot.java. Change the buttons to suit your drivers.
 *
 * INIT (before START)
 *   gamepad1 dpad left / right = BLUE / RED alliance
 *   gamepad1 right bumper      = lock the alliance in (START also locks it in)
 *   Then the turret homes and the flower raises. THE TURRET MOVES DURING INIT.
 *
 * GAMEPAD 1 - driver
 *   left stick   = drive / strafe          right stick = turn
 *   right bumper = slow mode (hold)
 *   Y / A        = flower raise / lower
 *
 * GAMEPAD 2 - operator
 *   A / B / X        = intake in / out / stop
 *   Y                = flywheel on / off
 *   dpad up / down   = next / previous speed in SHOOTER_SPEEDS
 *   left bumper      = auto-aim the turret (hold). Released: turret holds its angle.
 *   dpad left/right  = nudge the turret 5 degrees (when not auto-aiming)
 *   right stick btn  = turret back to straight ahead
 *   right trigger    = shoot (hold to keep shooting). Only fires when ready.
 *   right bumper     = override: shoot even if not ready (hold with the trigger)
 *   back             = home the turret again (robot stops driving while it homes)
 */
@TeleOp(name = "Test TeleOp", group = "Test")
public class TestTeleOpSubsystem extends LinearOpMode {

    // TUNE THESE ON THE ROBOT
    private static final double SLOW_DRIVE_SCALE = 0.40;
    private static final double NUDGE_DEG = 5.0;
    private static final double KICK_SEC  = 0.30;   // time for the kicker to push one piece in
    private static final double RESET_SEC = 0.30;   // time for the kicker to come back

    private enum ShotState { IDLE, KICKING, RESETTING }

    @Override
    public void runOpMode() {

        // ---------------- INIT ----------------
        char alliance = chooseAlliance();
        if (isStopRequested()) return;

        Robot robot = new Robot(hardwareMap, alliance);

        robot.turret.home(this);    // blocks until found or timed out
        robot.flower.raise();       // flower homes itself as long as update() keeps being called

        while (!isStarted() && !isStopRequested()) {
            robot.flower.update();
            telemetry.addData("Alliance", allianceName(alliance));
            robot.turret.addTelemetry(telemetry);
            robot.flower.addTelemetry(telemetry);
            telemetry.addLine(robot.turret.isHomed() ? "READY" : "TURRET NOT HOMED - press BACK (gamepad2) after start");
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        // ---------------- RUN ----------------
        ShotState shotState = ShotState.IDLE;
        ElapsedTime shotTimer = new ElapsedTime();
        boolean shooterOn = false;
        int speedIndex = 0;

        // Last loop's buttons, so one press = one action.
        boolean prevG1Y = false, prevG1A = false;
        boolean prevG2Y = false, prevG2Up = false, prevG2Down = false;
        boolean prevG2Left = false, prevG2Right = false;
        boolean prevG2Stick = false, prevG2Back = false;

        waitForStart();

        while (opModeIsActive()) {

            // ----- DRIVE -----
            double scale = gamepad1.right_bumper ? SLOW_DRIVE_SCALE : 1.0;
            robot.drive.drive(
                    -gamepad1.left_stick_y * scale,
                    gamepad1.left_stick_x * scale,
                    gamepad1.right_stick_x * scale);

            // ----- INTAKE -----
            if (gamepad2.a) {
                robot.intake.in();
            } else if (gamepad2.b) {
                robot.intake.out();
            } else if (gamepad2.x) {
                robot.intake.stop();
            }

            // ----- FLOWER -----
            if (gamepad1.y && !prevG1Y) robot.flower.raise();
            if (gamepad1.a && !prevG1A) robot.flower.lower();
            robot.flower.update();

            // ----- SHOOTER SPEED -----
            // setTargetVelocity() is only called when something CHANGES. Calling it every loop
            // would stop the shooter's "Time Until RGB Green" timer from ever recording.
            boolean speedChanged = false;
            if (gamepad2.y && !prevG2Y) {
                shooterOn = !shooterOn;
                speedChanged = true;
            }
            if (gamepad2.dpad_up && !prevG2Up && speedIndex < SHOOTER_SPEEDS.length - 1) {
                speedIndex++;
                speedChanged = true;
            }
            if (gamepad2.dpad_down && !prevG2Down && speedIndex > 0) {
                speedIndex--;
                speedChanged = true;
            }
            if (speedChanged) {
                robot.shooter.setTargetVelocity(shooterOn ? SHOOTER_SPEEDS[speedIndex] : 0.0);
            }
            robot.shooter.update();
            robot.rgb.showShooterStatus(robot.shooter);

            // ----- TURRET -----
            if (gamepad2.back && !prevG2Back) {
                robot.drive.stop();          // home() blocks, so make sure the robot is not rolling
                robot.turret.home(this);
            }

            boolean aiming = gamepad2.left_bumper;
            boolean tagVisible = false;
            if (aiming) {
                tagVisible = robot.autoAimTurret();
            } else {
                robot.vision.update();       // keep vision telemetry fresh
                if (gamepad2.dpad_left && !prevG2Left)   robot.turret.nudge(-NUDGE_DEG);
                if (gamepad2.dpad_right && !prevG2Right) robot.turret.nudge(NUDGE_DEG);
                if (gamepad2.right_stick_button && !prevG2Stick) robot.turret.setTargetAngle(0);
                robot.turret.holdTargetAngle();
            }

            // ----- SHOOTING -----
            // Ready = flywheel at speed AND turret settled: on the tag while auto-aiming,
            // or arrived at its preset angle otherwise.
            boolean ready = robot.isReadyToShoot();
            boolean wantShot = gamepad2.right_trigger > 0.5;
            boolean override = gamepad2.right_bumper;

            switch (shotState) {
                case IDLE:
                    if (wantShot && (ready || override)) {
                        robot.feeder.fire();
                        shotTimer.reset();
                        shotState = ShotState.KICKING;
                    } else if (!wantShot) {
                        robot.feeder.retract();
                    }
                    break;

                case KICKING:
                    if (shotTimer.seconds() >= KICK_SEC) {
                        robot.feeder.retractKicker();
                        shotTimer.reset();
                        shotState = ShotState.RESETTING;
                    }
                    break;

                case RESETTING:
                    if (shotTimer.seconds() >= RESET_SEC) {
                        shotState = ShotState.IDLE;
                    }
                    break;
            }

            // ----- REMEMBER BUTTONS -----
            prevG1Y = gamepad1.y;
            prevG1A = gamepad1.a;
            prevG2Y = gamepad2.y;
            prevG2Up = gamepad2.dpad_up;
            prevG2Down = gamepad2.dpad_down;
            prevG2Left = gamepad2.dpad_left;
            prevG2Right = gamepad2.dpad_right;
            prevG2Stick = gamepad2.right_stick_button;
            prevG2Back = gamepad2.back;

            // ----- TELEMETRY -----
            telemetry.addData("Alliance", allianceName(alliance));
            telemetry.addData("READY TO SHOOT", ready ? "YES" : "no");
            telemetry.addData("Shot State", shotState);
            telemetry.addData("Shooter", shooterOn ? "ON  speed #" + (speedIndex + 1) : "OFF");
            if (aiming) {
                telemetry.addData("Tag Visible", tagVisible);
                if (robot.turret.isAtLimit()) {
                    telemetry.addLine("TURRET AT LIMIT - TURN THE ROBOT");
                }
            }
            robot.turret.addTelemetry(telemetry);
            robot.shooter.addTelemetry(telemetry);
            robot.rgb.addTelemetry(telemetry);
            robot.flower.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stop();
    }

    /** Init-time alliance picker. Uses dpad + bumper so the Start+A / Start+B pairing press cannot pick by accident. */
    private char chooseAlliance() {
        char alliance = DEFAULT_ALLIANCE;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.y)  {
                if(alliance == BLUE_ALLIANCE)
                    alliance = RED_ALLIANCE;
                else
                    alliance = BLUE_ALLIANCE;
            }

            if (gamepad1.right_bumper) break;

            telemetry.addData("Alliance", allianceName(alliance));
            telemetry.addLine("Gamepad 1 Y to blue");
            telemetry.addLine("RIGHT BUMPER = lock in (turret will then home)");
            telemetry.update();
        }
        return alliance;
    }

    private static String allianceName(char alliance) {
        return alliance == RED_ALLIANCE ? "RED" : "BLUE";
    }
}


