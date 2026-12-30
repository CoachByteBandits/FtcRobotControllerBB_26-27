package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.AIMED_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.AIM_FUSE_KP;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.AIM_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.AIM_TOLERANCE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BANG_ENTER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BANG_EXIT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BLUE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BLUE_ALLIANCE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BOOSTER_DIRECTION;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.CAMERA_BORESIGHT_OFFSET_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.CAMERA_PITCH_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.CYAN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.DELTA_HEIGHT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FIELD_MID_Y;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWERLEFT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWERLIMIT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWERRIGHT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWER_DOWN_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWER_DOWN_TIME_SEC;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWER_LIMIT_PRESSED_STATE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWER_UP_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLOWER_UP_TIMEOUT_SEC;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLYWHEEL;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLYWHEELBOOSTER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GATE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GATE_IN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GATE_OUT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GREEN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.HIVE_AUDIENCE_X;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.HIVE_AUDIENCE_Y;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.HIVE_FAR_X;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.HIVE_FAR_Y;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.HOME_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.INTAKE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.KICKER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.KICKER_IN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.KICKER_OUT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.KP_AIM;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.LIMELIGHT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.MANUAL_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.MAX_AIM_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.MAX_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.MIN_AIM_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.MIN_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.ODO_AIM_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.POLLEN1_GREEN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.POLLEN1_RED;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.POLLEN2_GREEN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.POLLEN2_RED;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.RED;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.RED_ALLIANCE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.RGBCAM;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.RGBFW;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.RGB_OFF;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTERFW_DIRECTION;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_D;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_F;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_I;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_P;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_RGB_TOLERANCE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_SPEEDS;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOT_AIM_READY_LOOPS;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOT_AIM_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TICKS_PER_DEGREE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TURN_KP;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TURN_MAX_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TURN_MIN_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TURN_TIMEOUT_SEC;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TURN_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.TURRET_TRIM_DEG;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.ColorSensorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LEDLightStripSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MatchConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@TeleOp(name = "OdometryLL Fuse Teleop", group = "Test Teleop")
public class OdometryLLFuseTeleop extends LinearOpMode {

    private final ElapsedTime flowerTimer = new ElapsedTime();
    private final ElapsedTime rgbTimer = new ElapsedTime();
    private boolean rgbTimerStarted = false;
    private boolean rgbReachedGreen = false;
    private double rgbTimeToGreen = 0.0;
    private String pollenLightStatus = "OFF";

    private DcMotorEx intakeMotor, shooter, booster, turretMotor;
    private TurretSubsystem turret;
    private CRServo leftFlower, rightFlower;
    private Servo shooterGate, kicker, rgb, rgbLL;
    private DigitalChannel pollen1Green, pollen1Red;
    private DigitalChannel pollen2Green, pollen2Red;

    private DigitalChannel limitFlower;
    private LimelightSubsystem vision;

    private boolean previousDpadUp = false, previousDpadDown = false, previousY = false;
    private boolean previousLeftStickButton = false, previousRightStickButton = false;
    private boolean intakeOn = false;
    private double intakeDirection = 1.0;

    private boolean bangActive = false;
    // Flywheel: X = preset up, B = preset down, Y = apply / turn off
    private int presetIndex = -1;               // -1 = nothing selected yet
    private double activeVelocity = 0.0;      // 0 = flywheel off
    private boolean previousUpButton = false, previousDownButton = false;

    private enum FlowerState { IDLE, GOING_UP, GOING_DOWN;}
    private FlowerState flowerState = FlowerState.IDLE;

    private boolean homed = false;
    private double targetAngleDeg = 0.0;

    // Alliance
    private char alliance = MatchConfig.ALLIANCE == MatchConfig.Alliance.RED
            ? RED_ALLIANCE
            : BLUE_ALLIANCE;
    private boolean previousAllianceButton = false;

    // Odometry aim
    private boolean odoAim = false;
    private boolean aimAtFarCell = false;
    private boolean previousAimButton = false;
    private boolean previousFlipButton = false;

    // Fused aim (odometry + Limelight)
    private double visionTrimDeg = 0.0;
    private boolean haveVisionTrim = false;
    private int aimSettledLoops = 0;

    // Drive
    private boolean turretLocked = false;
    private boolean previousTurretLockButton = false;
    private boolean turning = false;
    private double turnTargetDeg = 0.0;
    private final ElapsedTime turnTimer = new ElapsedTime();
    private boolean previousTurnLeft = false, previousTurnRight = false;

    @Override
    public void runOpMode() {

        DrivetrainSubsystem dt = new DrivetrainSubsystem(hardwareMap);
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        LEDLightStripSubsystem ledLightStrip = new LEDLightStripSubsystem(hardwareMap);

        // Set the configured TeleOp starting position
        pinpoint.setPose(
                MatchConfig.TELEOP_START_X,
                MatchConfig.TELEOP_START_Y,
                MatchConfig.TELEOP_START_HEADING
        );
        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE);
        leftFlower = hardwareMap.get(CRServo.class, FLOWERLEFT);
        rightFlower = hardwareMap.get(CRServo.class, FLOWERRIGHT);
        limitFlower = hardwareMap.get(DigitalChannel.class, FLOWERLIMIT);
        limitFlower.setMode(DigitalChannel.Mode.INPUT);
        rgb = hardwareMap.get(Servo.class, RGBFW);
        rgbLL = hardwareMap.get(Servo.class, RGBCAM);
        shooterGate = hardwareMap.get(Servo.class, GATE);
        kicker = hardwareMap.get(Servo.class, KICKER);
        turret = new TurretSubsystem(hardwareMap);
        turretMotor = turret.getMotor();
        shooter = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        booster = hardwareMap.get(DcMotorEx.class, FLYWHEELBOOSTER);
        vision = new LimelightSubsystem(hardwareMap, LIMELIGHT);
        ColorSensorSubsystem pollen = new ColorSensorSubsystem(hardwareMap);

        // Initialize pollen RGB indicators
        pollen1Green = hardwareMap.get(DigitalChannel.class, POLLEN1_GREEN);
        pollen1Red = hardwareMap.get(DigitalChannel.class, POLLEN1_RED);

        pollen2Green = hardwareMap.get(DigitalChannel.class, POLLEN2_GREEN);
        pollen2Red = hardwareMap.get(DigitalChannel.class, POLLEN2_RED);

        pollen1Green.setMode(DigitalChannel.Mode.OUTPUT);
        pollen1Red.setMode(DigitalChannel.Mode.OUTPUT);
        pollen2Green.setMode(DigitalChannel.Mode.OUTPUT);
        pollen2Red.setMode(DigitalChannel.Mode.OUTPUT);

        // "true" means it is off
        pollen1Green.setState(true);
        pollen1Red.setState(true);
        pollen2Green.setState(true);
        pollen2Red.setState(true);

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFlower.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFlower.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterGate.setDirection(Servo.Direction.FORWARD);
        kicker.setDirection(Servo.Direction.REVERSE);
        // Opposite directions so both push the flywheel the same way
        shooter.setDirection(SHOOTERFW_DIRECTION);
        booster.setDirection(BOOSTER_DIRECTION);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        booster.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F));
        booster.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F));

        shooterGate.setPosition(GATE_IN);
        rgb.setPosition(CYAN);
        rgbLL.setPosition(RGB_OFF);
        kicker.setPosition(KICKER_IN);
        setFlowerPower(0.0);

        vision.setPipeline(alliance == RED_ALLIANCE ? 7 : 8);   // 7 = red, 8 = blue
        vision.start();

        // INIT: home flower and pick alliance
        boolean flowerAtTop = false;
        boolean flowerTimedOut = false;
        flowerTimer.reset();

        boolean turretHomingAttempted = false;
        double fusedErrorDeg = 180.0;

        while (!isStarted() && !isStopRequested()) {
            updateAlliance();
            pinpoint.update();

            // Home the turret once during INIT, before START is pressed.
            if (!turretHomingAttempted) {
                turretHomingAttempted = true;
                homed = turret.home(this);
            }

            boolean homePressed = limitFlower.getState() == FLOWER_LIMIT_PRESSED_STATE;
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

            telemetry.addData("ALLIANCE (gamepad1 Y)", alliance == RED_ALLIANCE ? "RED" : "BLUE");
            telemetry.addData("Flower Homed", flowerAtTop ? "YES - UP" : "NO - moving up");
            if (flowerTimedOut) telemetry.addData("WARNING", "Check flower switch and direction");
            telemetry.addData("Turret Homed", homed ? "YES" : "NO - check switches / wiring");
            telemetry.addLine("Ready - press START.");
            telemetry.update();
        }

        setFlowerPower(0.0);
        waitForStart();
        if (isStopRequested()) {
            vision.stop();
            return;
        }

        targetAngleDeg = HOME_ANGLE_DEG;
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(MANUAL_POWER);

        while (opModeIsActive()) {

            updateAlliance();

            //region DRIVETRAIN
            // Drivetrain always uses full available speed.
            double speed = 1.0;

            // Gamepad 1 X toggles the turret lock on/off.
            if (gamepad1.x && !previousTurretLockButton) {
                turretLocked = !turretLocked;
                if (turretLocked) {
                    odoAim = false;
                }
            }
            previousTurretLockButton = gamepad1.x;

            pinpoint.update();
            pollen.update();
            boolean shooterPollen = pollen.shooterSeesPollen();
            boolean intakePollen = pollen.intakeSeesPollen();
            updatePollenLights(shooterPollen, intakePollen);
            double heading = pinpoint.getHeadingDeg();
            double robotX = pinpoint.getX();
            double robotY = pinpoint.getY();

            double turnStep = 0.0;
            if (gamepad1.dpad_left && !previousTurnLeft) turnStep = 90.0;
            if (gamepad1.dpad_right && !previousTurnRight) turnStep = -90.0;
            previousTurnLeft = gamepad1.dpad_left;
            previousTurnRight = gamepad1.dpad_right;

            if (turnStep != 0.0) {
                turnTargetDeg = (turning ? turnTargetDeg : heading) + turnStep;
                turning = true;
                turnTimer.reset();
            }

            double axialIn = -gamepad1.left_stick_y;
            double lateralIn = gamepad1.left_stick_x;
            double yawIn = gamepad1.right_stick_x;
            double scale = speed / Math.max(1.0,
                    Math.abs(axialIn) + Math.abs(lateralIn) + Math.abs(yawIn));
            double yaw = yawIn * scale;

            if (turning) {
                double error = AngleUnit.normalizeDegrees(turnTargetDeg - heading);
                if (Math.abs(gamepad1.right_stick_x) > 0.1
                        || Math.abs(error) <= TURN_TOLERANCE_DEG
                        || turnTimer.seconds() > TURN_TIMEOUT_SEC) {
                    turning = false;
                } else {
                    double power = Range.clip(Math.abs(error) * TURN_KP,
                            TURN_MIN_POWER, TURN_MAX_POWER);
                    yaw = -Math.signum(error) * power;
                }
            }

            dt.drive(axialIn * scale, lateralIn * scale, yaw);
            //endregion

            //region TURRET AIMING
            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE
                    + HOME_ANGLE_DEG;

            vision.update();
            boolean hasTarget = vision.hasValidTarget() && vision.hasMyAllianceTags(alliance);
            double tx = 0.0, ty = 0.0, fwd = 0.0;
            if (hasTarget) {
                tx = vision.getTx();
                ty = vision.getTy();
                fwd = DELTA_HEIGHT / Math.tan(Math.toRadians(CAMERA_PITCH_DEG + ty));
            }

            // Four separate targets: tune each one without affecting the others
            double hiveX, hiveY;
            if (alliance == RED_ALLIANCE) {
                hiveX = aimAtFarCell ? HIVE_FAR_X : HIVE_AUDIENCE_X;
                hiveY = aimAtFarCell ? HIVE_FAR_Y : HIVE_AUDIENCE_Y;
            } else {
                hiveX = aimAtFarCell ? HIVE_FAR_X : HIVE_AUDIENCE_X;
                hiveY = aimAtFarCell ? HIVE_FAR_Y : HIVE_AUDIENCE_Y;
            }
            double hiveDistance = Math.hypot(hiveX - robotX, hiveY - robotY);
            double fieldBearing = Math.toDegrees(Math.atan2(hiveY - robotY, hiveX - robotX));
            // Field angles are + to the left; turret angles are + to the right
            double wantedTurretDeg = AngleUnit.normalizeDegrees(heading - fieldBearing)
                    + TURRET_TRIM_DEG;
            boolean outOfRange = wantedTurretDeg > MAX_ANGLE_DEG || wantedTurretDeg < MIN_ANGLE_DEG;

            if (turretLocked) {
                // Do not command the turret while its physical locking pin is engaged.
                turretMotor.setPower(0.0);
                odoAim = false;
            } else {
                // gamepad2 RIGHT TRIGGER: aim at the closest HIVE cell and keep tracking it
                boolean aimButton = gamepad2.right_trigger > 0.5;
                if (aimButton && !previousAimButton && homed) {
                    aimAtFarCell = robotY > FIELD_MID_Y;
                    odoAim = true;
                }
                previousAimButton = aimButton;

                // gamepad2 LEFT TRIGGER: override to the other cell
                boolean flipButton = gamepad2.left_trigger > 0.5;
                if (flipButton && !previousFlipButton && odoAim) aimAtFarCell = !aimAtFarCell;
                previousFlipButton = flipButton;

                // Any manual turret control cancels odometry aim
                if (gamepad2.a || gamepad2.guide || gamepad2.left_bumper || gamepad2.right_bumper) {
                    odoAim = false;
                }

                if (gamepad2.a) {
                    // Hold A: Limelight tracking
                    if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    }
                    double aimPower = 0.0;
                    if (hasTarget && Math.abs(tx) > AIM_TOLERANCE) {
                        aimPower = (AIM_SIGN * tx * KP_AIM) + (Math.signum(AIM_SIGN * tx) * MIN_AIM_POWER);
                        aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
                    }
                    if ((currentAngleDeg >= MAX_ANGLE_DEG && aimPower > 0)
                            || (currentAngleDeg <= MIN_ANGLE_DEG && aimPower < 0)) {
                        aimPower = 0.0;
                    }
                    turretMotor.setPower(aimPower);
                    targetAngleDeg = currentAngleDeg;   // stay here when A is released
                } else {
                    if (odoAim) {
                        targetAngleDeg = wantedTurretDeg;
                    } else if (gamepad2.guide) {
                        targetAngleDeg = 0.0;
                    } else if (gamepad2.left_bumper) {
                        targetAngleDeg -= 5.0;
                    } else if (gamepad2.right_bumper) {
                        targetAngleDeg += 5.0;
                    }
                    double odoAimDeg = wantedTurretDeg;

// Limelight on the turret: encoder angle + remaining tx error = absolute aim angle.
// If the camera is CHASSIS-mounted instead, use:
//   double visionAimDeg = AIM_SIGN * tx + CAMERA_CHASSIS_OFFSET_DEG; // no encoder needed
                    double visionAimDeg = currentAngleDeg + AIM_SIGN * (tx - CAMERA_BORESIGHT_OFFSET_DEG);

                    if (hasTarget) {   // TODO: also require result freshness < VISION_STALE_MS
                        visionTrimDeg = AngleUnit.normalizeDegrees(visionAimDeg - odoAimDeg);
                        haveVisionTrim = true;

                        // Optional smoothing (complementary filter): uncomment to low-pass the trim
                        // and reduce tx jitter instead of overwriting it:
                        // visionTrimDeg += 0.2 * AngleUnit.normalizeDegrees(visionAimDeg - odoAimDeg - visionTrimDeg);
                    }

                    double fuseTargetDeg = Range.clip(
                            odoAimDeg + (haveVisionTrim ? visionTrimDeg : 0.0),
                            MIN_ANGLE_DEG, MAX_ANGLE_DEG);

                    fusedErrorDeg = AngleUnit.normalizeDegrees(fuseTargetDeg - currentAngleDeg);

                    double aimPower = 0.0;
                    if (Math.abs(fusedErrorDeg) > AIM_TOLERANCE) {
                        aimPower = Math.signum(fusedErrorDeg)
                                * Math.max(Math.abs(fusedErrorDeg) * AIM_FUSE_KP, MIN_AIM_POWER);
                        aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
                    }
                    turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    turretMotor.setPower(aimPower);

                    targetAngleDeg = Range.clip(targetAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
                    turretMotor.setTargetPosition(
                            (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE));
                    if (turretMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    }
                    turretMotor.setPower(odoAim ? ODO_AIM_POWER : MANUAL_POWER);
                }
            }
            //endregion

            // rgbLL: alliance color only when the turret is actually pointed at the HIVE
            boolean aimedByOdo = !turretLocked && odoAim && !gamepad2.a && !outOfRange
                    && Math.abs(currentAngleDeg - wantedTurretDeg) <= AIMED_TOLERANCE_DEG;
            boolean aimedByCamera = !turretLocked && gamepad2.a && hasTarget
                    && Math.abs(tx) <= AIMED_TOLERANCE_DEG;
            boolean aimed = aimedByOdo || aimedByCamera;
            if (aimed) rgbLL.setPosition(alliance == RED_ALLIANCE ? RED : BLUE);
            else rgbLL.setPosition(RGB_OFF);

            //region INTAKE and Flower
            if (gamepad2.left_stick_button && !previousLeftStickButton) intakeOn = !intakeOn;
            if (gamepad2.right_stick_button && !previousRightStickButton) {
                intakeDirection = -intakeDirection;
            }
            previousLeftStickButton = gamepad2.left_stick_button;
            previousRightStickButton = gamepad2.right_stick_button;

            intakeMotor.setPower(intakeOn ? intakeDirection : 0.0);
            if (intakeOn && intakeDirection > 0) kicker.setPosition(KICKER_IN);

            boolean flowerLimitPressed = limitFlower.getState() == FLOWER_LIMIT_PRESSED_STATE;
            if (gamepad2.dpad_up && !previousDpadUp && !flowerLimitPressed) {
                flowerState = FlowerState.GOING_UP;
                flowerTimer.reset();
            } else if (gamepad2.dpad_down && !previousDpadDown) {
                flowerState = FlowerState.GOING_DOWN;
                flowerTimer.reset();
            }
            previousDpadUp = gamepad2.dpad_up;
            previousDpadDown = gamepad2.dpad_down;

            switch (flowerState) {
                case GOING_UP:
                    if (flowerLimitPressed || flowerTimer.seconds() >= FLOWER_UP_TIMEOUT_SEC) {
                        setFlowerPower(0.0);
                        flowerState = FlowerState.IDLE;
                    } else {
                        setFlowerPower(FLOWER_UP_POWER);
                    }
                    break;
                case GOING_DOWN:
                    if (flowerTimer.seconds() >= FLOWER_DOWN_TIME_SEC) {
                        setFlowerPower(0.0);
                        flowerState = FlowerState.IDLE;
                    } else {
                        setFlowerPower(FLOWER_DOWN_POWER);
                    }
                    break;
                default:
                    setFlowerPower(0.0);
                    break;
            }
            //endregion

            //region SHOOTER
            // X = next preset up, B = next preset down (selects only)
            if (gamepad2.x && !previousUpButton) {
                presetIndex = Math.min(presetIndex + 1, SHOOTER_SPEEDS.length - 1);
            }
            if (gamepad2.b && !previousDownButton && presetIndex > 0) {
                presetIndex--;
            }
            previousUpButton = gamepad2.x;
            previousDownButton = gamepad2.b;

            double selectedVelocity = presetIndex >= 0 ? SHOOTER_SPEEDS[presetIndex] : 0.0;

            // Y: run the selected speed. Y again with no change turns it off.
            if (gamepad2.y && !previousY && presetIndex >= 0) {
                activeVelocity = activeVelocity == selectedVelocity ? 0.0 : selectedVelocity;
            }
            previousY = gamepad2.y;

            boolean shooterRunning = activeVelocity > 0.0;
            double targetVelocity = activeVelocity;
            double velocityNow = shooter.getVelocity();

            if (shooterRunning) {
                if (velocityNow < targetVelocity - BANG_ENTER) {
                    bangActive = true;
                } else if (velocityNow > targetVelocity - BANG_EXIT) {
                    bangActive = false;
                }
                if (bangActive) {
                    shooter.setPower(1.0);
                    booster.setPower(1.0);
                } else {
                    shooter.setVelocity(targetVelocity);
                    booster.setVelocity(targetVelocity);
                }
            } else {
                bangActive = false;
                shooter.setVelocity(0.0);
                booster.setVelocity(0.0);
            }

            double shooterVelocity = Math.abs(shooter.getVelocity());
            boolean atTarget = shooterRunning
                    && Math.abs(shooterVelocity - targetVelocity) <= SHOOTER_RGB_TOLERANCE;
            boolean tooFast = shooterRunning && shooterVelocity > targetVelocity + SHOOTER_RGB_TOLERANCE;

            if (shooterRunning && !rgbTimerStarted) {
                rgbTimer.reset();
                rgbTimerStarted = true;
                rgbReachedGreen = false;
            }
            if (atTarget && rgbTimerStarted && !rgbReachedGreen) {
                rgbTimeToGreen = rgbTimer.seconds();
                rgbReachedGreen = true;
            }
            if (!shooterRunning) rgbTimerStarted = false;

            if (tooFast) rgb.setPosition(RED);
            else if (atTarget) rgb.setPosition(GREEN);
            else rgb.setPosition(CYAN);

            if (gamepad2.dpad_left && shooterRunning) {
                shooterGate.setPosition(GATE_OUT);
            } else if (gamepad2.dpad_right && shooterRunning) {
                shooterGate.setPosition(GATE_OUT);
                kicker.setPosition(KICKER_OUT);
            } else {
                shooterGate.setPosition(GATE_IN);
                kicker.setPosition(KICKER_IN);
            }
            //endregion

            boolean aimSettled = Math.abs(fusedErrorDeg) <= SHOOT_AIM_TOLERANCE_DEG;
            if (aimSettled) aimSettledLoops++; else aimSettledLoops = 0;
            boolean readyToShoot = aimSettledLoops >= SHOOT_AIM_READY_LOOPS && atTarget;
// Only open shooterGate / run kicker automatically when readyToShoot is true.

            //region TELEMETRY
            telemetry.addData("ALLIANCE", alliance == RED_ALLIANCE ? "RED" : "BLUE");
//          telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", robotX, robotY, heading);
            pinpoint.addTelemetry(telemetry);
            pollen.addTelemetry(telemetry);
            telemetry.addData("Pollen RGB", pollenLightStatus);
            telemetry.addData("Odo Aim", odoAim ? (aimAtFarCell ? "FAR cell" : "AUDIENCE cell") : "OFF");
            telemetry.addData("Hive Distance (odo)", "%.1f in", hiveDistance);
            if (odoAim && outOfRange) telemetry.addLine("HIVE OUT OF TURRET RANGE - TURN ROBOT");
            telemetry.addData("Turret target / now", "%.1f / %.1f", targetAngleDeg, currentAngleDeg);
            telemetry.addData("Homed", homed);
            telemetry.addData("Aimed at HIVE", aimed);
            telemetry.addData("Tag Visible", hasTarget);
            telemetry.addData("tx / FWD", "%.2f / %.1f", tx, fwd);
            telemetry.addData("Drive Speed", "100%");
            telemetry.addData("Turret Lock", turretLocked ? "LOCKED" : "UNLOCKED");
            telemetry.addData("Flywheel selected (X/B)", "%.0f", selectedVelocity);
            telemetry.addData("Flywheel running (Y)", shooterRunning ? String.format("%.0f", activeVelocity) : "OFF");
            telemetry.addData("Flywheel now", "%.0f", shooterVelocity);
            telemetry.addData("Booster now", "%.0f", booster.getVelocity());
            telemetry.addData("Time to Green", "%.2f s", rgbTimeToGreen);
            telemetry.addData("Flower State", flowerState);
            telemetry.update();
            //endregion
        }

        setFlowerPower(0.0);
        intakeMotor.setPower(0.0);
        shooter.setVelocity(0.0);
        booster.setVelocity(0.0);
        dt.leftFrontDrive.setPower(0.0);
        dt.leftBackDrive.setPower(0.0);
        dt.rightFrontDrive.setPower(0.0);
        dt.rightBackDrive.setPower(0.0);
        turretMotor.setPower(0.0);
        rgbLL.setPosition(RGB_OFF);
        pollen1Green.setState(true);
        pollen1Red.setState(true);
        pollen2Green.setState(true);
        pollen2Red.setState(true);
        vision.stop();
    }

    private void updatePollenLights(boolean sensor1, boolean sensor2) {

        if (sensor1 && sensor2) {

            // BOTH sensors detect pollen = RED

            pollen1Green.setState(true);
            pollen1Red.setState(false);

            pollen2Green.setState(true);
            pollen2Red.setState(false);

            pollenLightStatus = "RED - BOTH DETECTED";

        } else if (sensor1 || sensor2) {

            // ONE sensor detects pollen = YELLOW

            pollen1Green.setState(false);
            pollen1Red.setState(false);

            pollen2Green.setState(false);
            pollen2Red.setState(false);

            pollenLightStatus = "YELLOW - ONE DETECTED";

        } else {

            // NO pollen detected = OFF

            pollen1Green.setState(true);
            pollen1Red.setState(true);

            pollen2Green.setState(true);
            pollen2Red.setState(true);

            pollenLightStatus = "OFF - NO POLLEN";
        }
    }

    private void updateAlliance() {
        boolean pressed = gamepad1.y;
        if (pressed && !previousAllianceButton) {
            alliance = alliance == RED_ALLIANCE ? BLUE_ALLIANCE : RED_ALLIANCE;
            vision.setPipeline(alliance == RED_ALLIANCE ? 7 : 8);   // 7 = red, 8 = blue
        }
        previousAllianceButton = pressed;
    }

    private void setFlowerPower(double power) {
        leftFlower.setPower(power);
        rightFlower.setPower(power);
    }

}
