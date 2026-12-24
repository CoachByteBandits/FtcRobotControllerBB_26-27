package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;

@TeleOp(name = "CustomDT Turret V1", group = "Test")
public class CustomDT_Turret_V1 extends LinearOpMode {

    private ElapsedTime runtime = new ElapsedTime();
    private ElapsedTime flowerTimer = new ElapsedTime();
    private ElapsedTime rgbTimer = new ElapsedTime();

    //Measures time from shooter activation until RGB first reaches green
    private boolean rgbTimerStarted = false;
    private boolean rgbReachedGreen = false;
    private double rgbTimeToGreen = 0.0;

    private DcMotorEx leftFrontDrive;
    private DcMotorEx leftBackDrive;
    private DcMotorEx rightFrontDrive;
    private DcMotorEx rightBackDrive;
    private DcMotorEx intakeMotor;
    private DcMotorEx shooter;

    private CRServo leftFlower;
    private CRServo rightFlower;

    private Servo shooterGate;
    private Servo kicker;
    private Servo rgb;

    private DigitalChannel flowerLimit;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousY = false;
    private boolean previousShooterFaster = false;
    private boolean previousShooterSlower = false;
    private boolean yShooterOn = false;

    // SHOOTER PIDF CONSTANTS
    private double P = 1.75;
    private double I = 0.005;
    private double D = 0.025;
    private double F = 13.5;

    // BANG-BANG HYSTERESIS
    // Full power turns ON when velocity < target - BANG_ENTER
    // Full power turns OFF (PIDF takes over) when velocity > target - BANG_EXIT
    private static final double BANG_ENTER = 150.0;
    private static final double BANG_EXIT = 80.0;
    private boolean bangActive = false;

    // SHOOTER SPEED MODES
    private static final double[] SHOOTER_SPEEDS = {
            1170.0, 1180.0, 1200.0, 1220.0
    };

    // RGB tolerance: +/- 25 ticks/sec
    private static final double SHOOTER_RGB_TOLERANCE = 25.0;

    // Default shooter speed: 1170
    private int shooterSpeedIndex = 0;

    // SHOOTER SPECIFICATIONS

    static final double TICKS_PER_REV = 537.7;
    static final double MAX_RPM = 312.0;
    static final double SHOOTER_SPEED_LIMIT = 0.50;

    static final double MAX_TICKS_PER_SEC =
            ((MAX_RPM * TICKS_PER_REV) / 60.0)
                    * SHOOTER_SPEED_LIMIT;

    static final double Y_BUTTON_POWER = 0.60;
    static final double TRIGGER_MODE_MAX_POWER = 1.0;
    static final double TRIGGER_DEADBAND = 0.05;

    // RGB SETTINGS

    static final double CYAN = 0.56;
    static final double GREEN = 0.50;
    static final double RED = 0.67; // Adjust if your RGB pod uses a different red position

    // SHOOTER GATE

    static final double GATE_OUT = 0.2;
    static final double GATE_IN = 0.0;

    // KICKER SETTINGS

    static final double KICKER_OUT = 0.45;
    static final double KICKER_IN = 0.0;

    // FLOWER SETTINGS

    static final double FLOWER_UP_POWER = -0.8;
    static final double FLOWER_DOWN_POWER = 0.3;

    static final double FLOWER_DOWN_TIME_SEC = 1; // Original 1 second
    static final double FLOWER_UP_TIMEOUT_SEC = 2.5;

    private enum FlowerState {
        IDLE,
        GOING_UP,
        GOING_DOWN
    }

    private FlowerState flowerState = FlowerState.IDLE;
    private boolean flowerAtTop = false;
    private boolean flowerTimedOut = false;

    private void setFlowerPower(double power) {
        leftFlower.setPower(power);
        rightFlower.setPower(power);
    }

    // 1. Hardware constants
    static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    private double curr_velocity;

    // 2. Software rotation limits & tuning
    static final double MIN_ANGLE_DEG = -90.0;
    static final double MAX_ANGLE_DEG =  90.0;
    static final double MANUAL_POWER   =   0.25; // Speed for X/A/B preset moves
    static final double AIM_TOLERANCE =    1.0; // Deadband in degrees to prevent jitter
    static final double KP_AIM         =   0.015;// Proportional gain for Limelight tracking (tune as needed)- The offset between Limelight and turret
    static final double MIN_AIM_POWER  =   0.06; // Minimum power to overcome turret friction
    static final double MAX_AIM_POWER  =   0.30; // Max auto-aim speed

    // 3. Homing Variables
    // Positive power must turn the turret toward positive degrees (to the right, seen from above).
    // The switch trips at the EDGE of the magnet, not its center, so the turret may be a degree
    // or two off straight-ahead when it trips. Measure that and put it in HOME_ANGLE_DEG.
    static final double HOME_ANGLE_DEG  = -2.0;     // turret angle at the moment the switch trips; 0 = straight ahead
    static final double HOMING_POWER    = 0.25;    // creep speed while searching (always positive here)
    static final double SEARCH_DEG      = 90.0;    // how far to look each way from the starting position
    static final double HOMING_TIMEOUT  = 3.0;     // seconds before we give up

    // 4. Declaring hardware
    private DcMotorEx turretMotor;
    private DcMotorEx turretIntake;
    private MagnetLimitSubsystem limit;
    private LimelightSubsystem vision;

    //5. Alliance Team Colors
    private static final char RED_ALLIANCE = 'R';
    private static final char BLUE_ALLIANCE = 'B';

    private boolean homed = false;
    private double targetAngleDeg = 0.0;

    // Non-blocking turret intake pulse (replaces sleep(100))
    private static final double TURRET_INTAKE_PULSE_MS = 100.0;
    private final ElapsedTime turretIntakeTimer = new ElapsedTime();
    private boolean turretIntakeActive = false;

    @Override
    public void runOpMode() {

        // HARDWARE SETUP

        leftFrontDrive = hardwareMap.get(DcMotorEx.class, "leftFrontDrive");
        leftBackDrive = hardwareMap.get(DcMotorEx.class, "leftBackDrive");
        rightFrontDrive = hardwareMap.get(DcMotorEx.class, "rightFrontDrive");
        rightBackDrive = hardwareMap.get(DcMotorEx.class, "rightBackDrive");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        leftFlower = hardwareMap.get(CRServo.class, "leftFlower");
        rightFlower = hardwareMap.get(CRServo.class, "rightFlower");

        shooter = hardwareMap.get(DcMotorEx.class, "turretFlywheel");

        shooterGate = hardwareMap.get(Servo.class, "shooterGate");
        kicker = hardwareMap.get(Servo.class, "kicker");
        rgb = hardwareMap.get(Servo.class, "rgbFW");

        flowerLimit = hardwareMap.get(DigitalChannel.class, "flowerLimit");
        flowerLimit.setMode(DigitalChannel.Mode.INPUT);

        //1. Initialize Hardware
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretIntake = hardwareMap.get(DcMotorEx.class, "turretIntake");
        limit = new MagnetLimitSubsystem(hardwareMap, "limit");
        vision = new LimelightSubsystem(hardwareMap, "limelight");

        // MOTOR DIRECTIONS

        leftFrontDrive.setDirection(DcMotorEx.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotorEx.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotorEx.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotorEx.Direction.FORWARD);

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFlower.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFlower.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter.setDirection(DcMotorEx.Direction.FORWARD);
        shooterGate.setDirection(Servo.Direction.FORWARD);
        kicker.setDirection(Servo.Direction.REVERSE);

        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // SHOOTER MODE
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Apply PIDF coefficients ONLY to the shooter
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F));

        // Initial Positions

        shooterGate.setPosition(GATE_IN);
        rgb.setPosition(CYAN);
        kicker.setPosition(KICKER_IN);
        setFlowerPower(0.0);

        curr_velocity = 0.0;

        vision.start();

        // Flower Homing

        flowerAtTop = false;
        flowerTimedOut = false;
        flowerTimer.reset();

        telemetry.addData("Status", "Initializing - homing flower");
        telemetry.update();

        while (!isStarted() && !isStopRequested()) {

            boolean homePressed = flowerLimit.getState();

            if (!flowerAtTop && !flowerTimedOut) {

                if (homePressed) {
                    setFlowerPower(0.0);
                    flowerAtTop = true;

                } else if (flowerTimer.seconds() >= FLOWER_UP_TIMEOUT_SEC) {
                    setFlowerPower(0.0);
                    flowerTimedOut = true;

                } else {
                    setFlowerPower(FLOWER_UP_POWER);
                }
            }

            telemetry.addData("Flower Homed",
                    flowerAtTop ? "YES - UP" : "NO - moving up");

            telemetry.addData("Flower Limit Switch",
                    homePressed ? "PRESSED" : "NOT PRESSED");

            if (flowerTimedOut) {
                telemetry.addData("WARNING",
                        "Check flower switch and direction");
            }

            telemetry.addLine("Ready- Press start to home turret.");

            telemetry.update();
        }

        setFlowerPower(0.0);

        waitForStart();
        runtime.reset();

        // Home Turret
        homed = homeTurret();

        // Hold initial home position
        targetAngleDeg = HOME_ANGLE_DEG;
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(MANUAL_POWER);

        while (opModeIsActive()) {

            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;

            double leftFrontPower = axial + lateral + yaw;
            double rightFrontPower = axial - lateral - yaw;
            double leftBackPower = axial - lateral + yaw;
            double rightBackPower = axial + lateral - yaw;

            double max = Math.max(
                    Math.abs(leftFrontPower),
                    Math.abs(rightFrontPower));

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

            // TURRET AIMING

            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
            double tx = 0.0;
            boolean hasTarget = false;

            // Hold Right Bumper to auto-track with Limelight

            if (gamepad1.right_bumper) {
                // AUTO-AIM MODE: Use direct proportional velocity control so turret tracks smoothly both left and right
                if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }

                // If using an IMU/Odometry heading, pass it here for MegaTag2:
                // double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                // vision.updateWithOrientation(headingDeg, 0);

                vision.update();

                double aimPower = 0.0;

                if (vision.hasValidTarget() && vision.hasMyAllianceTags(RED_ALLIANCE)) {
                    hasTarget = true;
                    tx = vision.getTx(); // Horizontal offset in degrees

                    if (Math.abs(tx) > AIM_TOLERANCE) {
                        // Positive tx -> positive power (turn right)
                        // Negative tx -> negative power (turn left)
                        // Flip signs below ONLY if turret rotates away from the tag
                        aimPower = (-tx * KP_AIM) + (Math.signum(-tx) * MIN_AIM_POWER);
                        aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
                    }

                }


                // Enforce software rotation limits so cables never wrap
                if ((currentAngleDeg >= MAX_ANGLE_DEG && aimPower > 0) || (currentAngleDeg <= MIN_ANGLE_DEG && aimPower < 0)) {
                    aimPower = 0.0;
                }
                turretMotor.setPower(aimPower);
            } else {

                // MANUAL PRESET MODE: Use RUN_TO_POSITION to hold angle
                if (turretMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                    int holdTicks = (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
                    turretMotor.setTargetPosition(holdTicks);
                    turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                }
                // Manual fallback controls when not auto-aiming
                if (gamepad1.a) {
                    targetAngleDeg = 0.0;
                } else if (gamepad1.x) {
                    targetAngleDeg = -5.0;
                } else if (gamepad1.b) {
                    targetAngleDeg = 5.0;
                }

                // Command motor
                targetAngleDeg = Range.clip(targetAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
                int targetTicks = (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
                turretMotor.setTargetPosition(targetTicks);
                turretMotor.setPower(MANUAL_POWER);
            }

            // TURRET INTAKE (non-blocking pulse)
            if (gamepad1.y) {
                turretIntake.setPower(-0.25);
                turretIntakeTimer.reset();
                turretIntakeActive = true;
            } else if (turretIntakeActive
                    && turretIntakeTimer.milliseconds() >= TURRET_INTAKE_PULSE_MS) {
                turretIntake.setPower(0.0);
                turretIntakeActive = false;
            }

            // MAIN INTAKE

            if (gamepad2.a) {
                intakeMotor.setPower(1.0);
                kicker.setPosition(KICKER_IN);

            } else if (gamepad2.b) {
                intakeMotor.setPower(-1.0);

            } else if (gamepad2.x) {
                intakeMotor.setPower(0.0);
            }

            // FLOWER TRANSFER STATE MACHINE

            boolean flowerLimitPressed = flowerLimit.getState();

            boolean dpadUpPressed =
                    gamepad2.dpad_up && !previousDpadUp;

            boolean dpadDownPressed =
                    gamepad2.dpad_down && !previousDpadDown;

            if (dpadUpPressed && !flowerLimitPressed) {

                flowerTimedOut = false;
                flowerAtTop = false;
                flowerState = FlowerState.GOING_UP;
                flowerTimer.reset();

            } else if (dpadDownPressed) {

                flowerAtTop = false;
                flowerTimedOut = false;
                flowerState = FlowerState.GOING_DOWN;
                flowerTimer.reset();
            }

            switch (flowerState) {

                case GOING_UP:

                    if (flowerLimitPressed) {

                        setFlowerPower(0.0);
                        flowerAtTop = true;
                        flowerTimedOut = false;
                        flowerState = FlowerState.IDLE;

                    } else if (flowerTimer.seconds()
                            >= FLOWER_UP_TIMEOUT_SEC) {

                        setFlowerPower(0.0);
                        flowerTimedOut = true;
                        flowerState = FlowerState.IDLE;

                    } else {
                        setFlowerPower(FLOWER_UP_POWER);
                    }

                    break;

                case GOING_DOWN:

                    if (flowerTimer.seconds()
                            >= FLOWER_DOWN_TIME_SEC) {

                        setFlowerPower(0.0);
                        flowerState = FlowerState.IDLE;

                    } else {
                        setFlowerPower(FLOWER_DOWN_POWER);
                    }

                    break;

                case IDLE:
                default:

                    setFlowerPower(0.0);
                    break;
            }

            previousDpadUp = gamepad2.dpad_up;
            previousDpadDown = gamepad2.dpad_down;

            // Replaced by the turret flywheel controls below (kept for reference)
            /*
            // SHOOTER CONTROLS

            // RB = Increase speed
            // LB = Decrease speed
            // Y = Toggle shooter

            boolean yPressed = gamepad2.y && !previousY;
            previousY = gamepad2.y;

            boolean shooterFasterPressed =
                    gamepad2.right_bumper && !previousShooterFaster;

            boolean shooterSlowerPressed =
                    gamepad2.left_bumper && !previousShooterSlower;

            previousShooterFaster = gamepad2.right_bumper;
            previousShooterSlower = gamepad2.left_bumper;

            if (shooterFasterPressed) {

                shooterSpeedIndex = Math.min(
                        shooterSpeedIndex + 1,
                        SHOOTER_SPEEDS.length - 1);

            } else if (shooterSlowerPressed) {

                shooterSpeedIndex = Math.max(
                        shooterSpeedIndex - 1, 0);
            }

            if (yPressed) {
                yShooterOn = !yShooterOn;
            }

            // TRIGGER CONTROL

            double triggerInput =
                    gamepad2.right_trigger - gamepad2.left_trigger;

            if (Math.abs(triggerInput) > TRIGGER_DEADBAND) {
                yShooterOn = false;
            }

            boolean shooterRunning =
                    Math.abs(triggerInput) > TRIGGER_DEADBAND
                            || yShooterOn;

            double shooterDirection = 1.0;

            if (Math.abs(triggerInput) > TRIGGER_DEADBAND) {
                shooterDirection = Math.signum(triggerInput);
            }

            // SELECTED SHOOTER TARGET

            double shooterTargetVelocity =
                    SHOOTER_SPEEDS[shooterSpeedIndex];
            */

            // TURRET FLYWHEEL CONTROLS (gamepad1 triggers)

            if (gamepad1.right_trigger_pressed){
                curr_velocity += 10;
            }
            if (gamepad1.left_trigger_pressed){
                curr_velocity -= 10;
            }

            boolean shooterRunning = curr_velocity != 0.0;
            double shooterDirection = curr_velocity < 0 ? -1.0 : 1.0;
            double shooterTargetVelocity = Math.abs(curr_velocity);

            // SHOOTER OUTPUT: BANG-BANG + PIDF HYBRID WITH HYSTERESIS

            double velocityNow = shooter.getVelocity();

            if (shooterRunning && shooterDirection > 0) {

                if (velocityNow < shooterTargetVelocity - BANG_ENTER) {
                    bangActive = true;
                } else if (velocityNow > shooterTargetVelocity - BANG_EXIT) {
                    bangActive = false;
                }

                if (bangActive) {
                    shooter.setPower(1.0);                        // bang-bang: catch up
                } else {
                    shooter.setVelocity(shooterTargetVelocity);   // PIDF: hold
                }

            } else if (shooterRunning) {

                bangActive = false;
                shooter.setVelocity(-shooterTargetVelocity);      // reverse: PIDF only

            } else {

                bangActive = false;
                shooter.setVelocity(0.0);
            }

            // MEASURED SHOOTER VELOCITY

            double shooterVelocity =
                    Math.abs(shooter.getVelocity());

            // RGB POD CONTROL
            // Green: within +/- SHOOTER_RGB_TOLERANCE ticks/sec of target.
            // Red: more than 40 ticks/sec above target.
            // Cyan: all other conditions.

            boolean shooterAtTarget =
                    shooterRunning &&
                            Math.abs(shooterVelocity - shooterTargetVelocity)
                                    <= SHOOTER_RGB_TOLERANCE;

            // RGB TIME TRACKING
            // Start timing when the shooter first turns on.
            if (shooterRunning && !rgbTimerStarted) {
                rgbTimer.reset();
                rgbTimerStarted = true;
                rgbReachedGreen = false;
                rgbTimeToGreen = 0.0;
            }

            // Save the first time the shooter reaches the green tolerance.
            if (shooterAtTarget && rgbTimerStarted && !rgbReachedGreen
                    && !gamepad1.right_trigger_pressed
                    && !gamepad1.left_trigger_pressed) {
                rgbTimeToGreen = rgbTimer.seconds();
                rgbReachedGreen = true;
            }

            // Allow the next shooter activation to start a new timing run.
            if (!shooterRunning) {
                rgbTimerStarted = false;
            }

            boolean shooterTooFast =
                    shooterRunning &&
                            shooterVelocity > shooterTargetVelocity + 40.0;

            if (shooterTooFast) {
                rgb.setPosition(RED);
            } else if (shooterAtTarget) {
                rgb.setPosition(GREEN);
            } else {
                rgb.setPosition(CYAN);
            }

            // SHOOTER RPM

            double shooterRPM =
                    (shooterVelocity / TICKS_PER_REV) * 60.0;

            // Shooter Gate and Kicker Actuation

            if (gamepad2.dpad_left) {
                shooterGate.setPosition(GATE_OUT);
            } else if (gamepad2.dpad_right){
                shooterGate.setPosition(GATE_OUT);
                kicker.setPosition(KICKER_OUT);
            } else {
                shooterGate.setPosition(GATE_IN);
                kicker.setPosition(KICKER_IN);
            }

            // Kicker

//            if (gamepad2.dpad_right) {
//                shooterGate.setPosition(GATE_OUT);
//                sleep(150);
//                kicker.setPosition(KICKER_OUT);
//            } else {
//                shooterGate.setPosition(GATE_IN);
//                sleep(50);
//                kicker.setPosition(KICKER_IN);
//            }

            // TELEMETRY

            telemetry.addData("FL Wheel", leftFrontPower);
            telemetry.addData("FR Wheel", rightFrontPower);
            telemetry.addData("BL Wheel", leftBackPower);
            telemetry.addData("BR Wheel", rightBackPower);

            telemetry.addData("Intake Power",
                    intakeMotor.getPower());

            telemetry.addData("Flower State", flowerState);

            telemetry.addData("Flower Limit Switch",
                    flowerLimitPressed ? "PRESSED" : "NOT PRESSED");

            /*
            telemetry.addData("Y Button Pressed", yShooterOn);

            telemetry.addData("Shooter Speed Mode",
                    shooterSpeedIndex + 1);
            */

            telemetry.addData("Shooter Selected Target",
                    "%.0f ticks/sec", curr_velocity);

            telemetry.addData("Shooter Measured RPM",
                    "%.1f", shooterRPM);

            telemetry.addData("Shooter Measured Velocity",
                    "%.1f ticks/sec", shooterVelocity);

            telemetry.addData("Bang-Bang",
                    bangActive ? "FULL POWER" : "PIDF");

            telemetry.addData("RGB Status",
                    shooterTooFast ? "RED - TOO FAST" :
                            shooterAtTarget ? "GREEN - AT TARGET" :
                                    "CYAN - NOT AT TARGET");

            if (rgbReachedGreen) {
                telemetry.addData("Time Until RGB Green",
                        "%.2f seconds", rgbTimeToGreen);
            } else if (shooterRunning) {
                telemetry.addData("Time Until RGB Green",
                        "Timing... %.2f seconds", rgbTimer.seconds());
            } else {
                telemetry.addData("Time Until RGB Green",
                        "Waiting for shooter");
            }

            telemetry.addData("Shooter Target RPM",
                    "%.1f RPM",
                    (shooterTargetVelocity / TICKS_PER_REV) * 60.0);

            telemetry.addData("Shooter Gate Position", shooterGate.getPosition());
            telemetry.addData("Kicker Position", kicker.getPosition());

            telemetry.addData("Homed", homed);
            telemetry.addData("Magnet Triggered", limit.isTriggered());
            telemetry.addData("Auto-Aim Active", gamepad1.right_bumper);
            telemetry.addData("Target Visible", hasTarget);
            telemetry.addData("tx (deg)", "%.2f", tx);
            telemetry.addData("Target Angle (deg)", "%.1f", targetAngleDeg);
            telemetry.addData("Current Angle (deg)", "%.1f", currentAngleDeg);

            telemetry.update();
        }

        // STOP MOTORS

        setFlowerPower(0.0);
        intakeMotor.setPower(0.0);
        shooter.setVelocity(0.0);

        leftFrontDrive.setPower(0.0);
        leftBackDrive.setPower(0.0);
        rightFrontDrive.setPower(0.0);
        rightBackDrive.setPower(0.0);

        turretMotor.setPower(0.0);
        turretIntake.setPower(0.0);
        vision.stop(); // Stop polling when OpMode ends
    }

    private boolean homeTurret(){
        if (isMagnetDetected()){
            zeroTurretEncoder();
            return true;
        }
        ElapsedTime timeout = new ElapsedTime();
        int maxSearchTicks = (int) (SEARCH_DEG*TICKS_PER_DEGREE);

        //Phase 1- Sweeping right
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setPower(HOMING_POWER);
        while (opModeIsActive() && !isMagnetDetected()){
            if (Math.abs(turretMotor.getCurrentPosition()) >= maxSearchTicks || timeout.seconds()>HOMING_TIMEOUT){
                break;  //Sweeping right did not find magnet, now sweeping left
            }
            telemetry.addLine("Homing right...");
            telemetry.addData("Current Pos", turretMotor.getCurrentPosition());
            telemetry.update();
        }
        if (isMagnetDetected()){
            turretMotor.setPower(0);
            sleep(50);
            zeroTurretEncoder();
            return true;
        }

        // Phase 2: Sweep left (negative ticks)
        timeout.reset();
        turretMotor.setPower(-HOMING_POWER);
        while (opModeIsActive() && !isMagnetDetected()){
            if (turretMotor.getCurrentPosition() <= -maxSearchTicks || timeout.seconds()>HOMING_TIMEOUT){
                turretMotor.setPower(0);
                telemetry.addLine("HOMING FAILED");
                telemetry.update();
                return false;
            }
            telemetry.addLine("Homing left...");
            telemetry.addData("Current Pos", turretMotor.getCurrentPosition());
            telemetry.update();
        }
        turretMotor.setPower(0);
        sleep(50);

        if (isMagnetDetected()) {
            zeroTurretEncoder();
            return true;
        }
        return false;


    }

    private boolean isMagnetDetected(){
        telemetry.addData("isMagnetDetected: ", limit.isTriggered());
        telemetry.update();
        return limit.isTriggered();
    }

    private void zeroTurretEncoder(){
        turretMotor.setPower(0);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    }
}