package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

/**
 * TeleOp Mode built on Robot.java mapped to the Driver and Operator control tables.

 * INIT (before START)
 *   gamepad1 Y            = Change Alliance Color (BLUE <-> RED)
 *   gamepad1 right bumper = Finalize and Lock Alliance

 * GAMEPAD 1 - Driver
 *   left stick           = Straight / Strafe (Drivetrain)
 *   right stick          = Turn (Drivetrain)
 *   B / X                = Increase / Decrease movement speed by 20% intervals (0% min, 100% max)
 *   dpad up / down       = Flower Up / Down
 *   dpad left / right    = Turn 90 degrees left / right

 * GAMEPAD 2 - Operator
 *   left stick click     = Intake motor ON / OFF
 *   right stick click    = Intake direction change (default: inflow)
 *   A                    = Hold to enable/disable Limelight tracking
 *   B / X                = Increase / Decrease flywheel speed by 10 TPS
 *   Y (hold)             = Spin turret until Limelight camera finds the AprilTag
 *   right / left bumper  = Turn turret 5 degrees right / left per click
 *   dpad up              = Set target angle to current turret angle
 *   dpad down            = Set current turret position to 0
 *   dpad left (hold)     = Activate shooter gate ONLY
 *   dpad right (hold)    = Activate shooter gate and kicker
 *   guide / back         = Home turret to 0
 */

@TeleOp(name = "Test TeleOp- All Subsystems", group = "Test")
public class TestTeleOpSubsystem extends LinearOpMode {

    private static final double NUDGE_DEG = 5.0;

    // 90-degree turn variables
    private GoBildaPinpointDriver pinpoint;
    private boolean turning = false;
    private double turnTargetDeg = 0.0;
    private final ElapsedTime turnTimer = new ElapsedTime();

    @Override
    public void runOpMode() {

        // ---------------- INIT ----------------
        char alliance = chooseAlliance();
        if (isStopRequested()) return;

        Robot robot = new Robot(hardwareMap, alliance);

        // Optional Pinpoint IMU initialization for 90-degree turns
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT);
            pinpoint.recalibrateIMU();
        } catch (Exception e) {
            pinpoint = null;
        }

        robot.turret.home(this);    // blocks until found or timed out
        robot.flower.raise();       // flower homes itself as long as update() keeps being called

        while (!isStarted() && !isStopRequested()) {
            robot.flower.update();
            telemetry.addData("Alliance", allianceName(alliance));
            robot.turret.addTelemetry(telemetry);
            robot.flower.addTelemetry(telemetry);
            telemetry.addLine(robot.turret.isHomed() ? "READY" : "TURRET NOT HOMED - press GUIDE/BACK (gamepad2) after start");
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        // ---------------- RUN ----------------
        double driveSpeedScale = 1.0; // Starts at 100%

        boolean intakeRunning = false;
        boolean intakeInflow = true; // default inflow direction

        // Last loop's buttons for single-press actions
        boolean prevG1B = false, prevG1X = false;
        boolean prevG1Up = false, prevG1Down = false;
        boolean prevG1Left = false, prevG1Right = false;

        boolean prevG2LeftStickBtn = false, prevG2RightStickBtn = false;
        boolean prevG2B = false, prevG2X = false;
        boolean prevG2RightBumper = false, prevG2LeftBumper = false;
        boolean prevG2Up = false, prevG2Down = false;
        boolean prevG2Home = false;

        boolean trackingA = false;
        boolean prevG2A;
        boolean prevG2Y;

        while (opModeIsActive()) {

            // =========================================================================
            //region GAMEPAD 1 - DRIVER
            // =========================================================================

            // ----- MOVEMENT MOTOR SPEEDS (B = +20%, X = -20%) -----
            if (gamepad1.b && !prevG1B) {
                driveSpeedScale = Math.min(driveSpeedScale + 0.20, 1.0);
            }
            if (gamepad1.x && !prevG1X) {
                driveSpeedScale = Math.max(driveSpeedScale - 0.20, 0.0);
            }

            // ----- 90 DEGREE TURNS (D-Pad Left / Right) -----
            double turnStep = 0.0;
            if (gamepad1.dpad_left && !prevG1Left)   turnStep = 90.0;
            if (gamepad1.dpad_right && !prevG1Right) turnStep = -90.0;

            double yaw = gamepad1.right_stick_x * driveSpeedScale;

            if (pinpoint != null) {
                pinpoint.update();
                double heading = pinpoint.getHeading(AngleUnit.DEGREES);

                if (turnStep != 0.0) {
                    turnTargetDeg = (turning ? turnTargetDeg : heading) + turnStep;
                    turning = true;
                    turnTimer.reset();
                }

                if (turning) {
                    double error = AngleUnit.normalizeDegrees(turnTargetDeg - heading);
                    if (Math.abs(gamepad1.right_stick_x) > 0.1
                            || Math.abs(error) <= TURN_TOLERANCE_DEG
                            || turnTimer.seconds() > TURN_TIMEOUT_SEC) {
                        turning = false;
                    } else {
                        double power = Range.clip(Math.abs(error) * TURN_KP, TURN_MIN_POWER, TURN_MAX_POWER);
                        yaw = -Math.signum(error) * power;
                    }
                }
            }

            // ----- DRIVE -----
            robot.drive.drive(
                    -gamepad1.left_stick_y * driveSpeedScale,
                    gamepad1.left_stick_x * driveSpeedScale,
                    yaw);

            // ----- FLOWER (D-Pad Up / Down) -----
            if (gamepad1.dpad_up && !prevG1Up)     robot.flower.raise();
            if (gamepad1.dpad_down && !prevG1Down) robot.flower.lower();
            robot.flower.update();
            //end region

            //region Operator Controls
            // =========================================================================
            // GAMEPAD 2 - OPERATOR
            // =========================================================================

            // ----- INTAKE (Left Stick Click = ON/OFF, Right Stick Click = Direction) -----
            if (gamepad2.left_stick_button && !prevG2LeftStickBtn) {
                intakeRunning = !intakeRunning;
            }
            if (gamepad2.right_stick_button && !prevG2RightStickBtn) {
                intakeInflow = !intakeInflow;
            }

            if (intakeRunning) {
                if (intakeInflow) {
                    robot.intake.in();
                } else {
                    robot.intake.out();
                }
            } else {
                robot.intake.stop();
            }

            // ----- FLYWHEEL SPEED (B = +10 TPS, X = -10 TPS) -----
            if (gamepad2.b && !prevG2B) {
                robot.shooter.changeTargetVelocity(10.0);
            }
            if (gamepad2.x && !prevG2X) {
                robot.shooter.changeTargetVelocity(-10.0);
            }
            robot.shooter.update();
            robot.rgbFW.showShooterStatus(robot.shooter);
            //endregion


            //region ----- TURRET & LIMELIGHT -----
            boolean homeButton = gamepad2.guide || gamepad2.back;
            if (homeButton && !prevG2Home) {
                robot.drive.stop();
                robot.turret.home(this);
            }
            prevG2Y = gamepad2.y;
            prevG2A = gamepad2.a;

            //enable disable Auto Tracking
            if (gamepad2.a && !prevG2A) {
                trackingA = !trackingA;
            }
            //trackingA = true;
            prevG2A = gamepad2.a;

            if (trackingA) {
                robot.autoAimTurret();
            } else if (gamepad2.y) {
                // Y: Spin turret until Limelight camera finds the AprilTag
                boolean tagFound = robot.autoAimTurret();
                if (!tagFound) {
                    robot.turret.nudge(20.0);
                }

                prevG2Y = gamepad2.y;
            } else {
                robot.vision.update(); // keep vision telemetry fresh
                if (gamepad2.right_bumper && !prevG2RightBumper) robot.turret.nudge(NUDGE_DEG);
                if (gamepad2.left_bumper && !prevG2LeftBumper)   robot.turret.nudge(-NUDGE_DEG);
                if (gamepad2.dpad_up && !prevG2Up)               robot.turret.setTargetAngle(robot.turret.getCurrentAngleDeg());
                if (gamepad2.dpad_down && !prevG2Down)           robot.turret.zeroHere();
                robot.turret.holdTargetAngle();
            }
            //endregion

            // ----- SHOOTER GATE & KICKER (D-Pad Left = Gate ONLY, D-Pad Right = Gate + Kicker) -----
            if (gamepad2.dpad_right) {
                robot.feeder.fire(); // Gate out and kicker out
            } else if (gamepad2.dpad_left) {
                robot.feeder.openGate(); // Gate out ONLY (kicker retracted)
            } else {
                robot.feeder.retract(); // Retract both
            }

            // ----- REMEMBER BUTTONS -----
            prevG1B = gamepad1.b;
            prevG1X = gamepad1.x;
            prevG1Up = gamepad1.dpad_up;
            prevG1Down = gamepad1.dpad_down;
            prevG1Left = gamepad1.dpad_left;
            prevG1Right = gamepad1.dpad_right;

            prevG2LeftStickBtn = gamepad2.left_stick_button;
            prevG2RightStickBtn = gamepad2.right_stick_button;
            prevG2B = gamepad2.b;
            prevG2X = gamepad2.x;
            prevG2RightBumper = gamepad2.right_bumper;
            prevG2LeftBumper = gamepad2.left_bumper;
            prevG2Up = gamepad2.dpad_up;
            prevG2Down = gamepad2.dpad_down;
            prevG2Home = homeButton;

            // ----- TELEMETRY -----
            telemetry.addData("Alliance", allianceName(alliance));
            telemetry.addData("Target Visible", robot.vision.hasValidTarget());
            telemetry.addData("Drive Speed Scale", "%.0f%%", driveSpeedScale * 100);
            telemetry.addData("Intake", intakeRunning ? (intakeInflow ? "INFLOW" : "OUTFLOW") : "OFF");
            telemetry.addData("Tracking A", trackingA ? "HOLD TRACKING" : prevG2Y ? "SPIN SEARCH" : "OFF");
            if (robot.turret.isAtLimit()) {
                telemetry.addLine("TURRET AT LIMIT - TURN THE ROBOT");
            }
            robot.turret.addTelemetry(telemetry);
            robot.shooter.addTelemetry(telemetry);
            robot.rgbFW.addTelemetry(telemetry);
            robot.flower.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stop();
    }

    /** Init-time alliance picker: Y changes alliance color, Right Bumper locks it in. */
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
            telemetry.addLine("gamepad1 Y = Change Alliance Color");
            telemetry.addLine("gamepad1 RIGHT BUMPER = Finalize and Lock Alliance");
            telemetry.update();
        }
        return alliance;
    }

    private static String allianceName(char alliance) {
        return alliance == RED_ALLIANCE ? "RED" : "BLUE";
    }
}
