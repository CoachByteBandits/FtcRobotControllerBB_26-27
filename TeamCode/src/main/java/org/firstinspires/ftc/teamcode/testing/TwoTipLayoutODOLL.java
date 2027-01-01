
package org.firstinspires.ftc.teamcode.testing;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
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
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.MatchConfig;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;

@Autonomous(name = "TwoTipLayoutOdoLL", group = "LINEAR OPMODE")
public class TwoTipLayoutODOLL extends OpMode {

    static final double SHOT_1_VELOCITY = 1160;
    static final double SHOT_2_VELOCITY = 1180;
    static final double SHOT_3_VELOCITY = 1160;
    static final double SHOT_4_VELOCITY = 1160;

    // ============================================================
    // SETTINGS
    // ============================================================

    static final double PARK_CUTOFF_SEC = 30.0;

    static final int FEED_MS = 3500;
    static final int FLOWER_PICKUP_MS = 700;
    static final int HIVE_TIP_CHECK_MS = 500;

    static final double SHOT_1_GATE_THRESHOLD = 1120;
    static final double SHOT_2_GATE_THRESHOLD = 1150;
    static final double SHOT_3_GATE_THRESHOLD = 1150;
    static final double SHOT_4_GATE_THRESHOLD = 1150;

    static final double SHOT_READY_TIMEOUT_SEC = 2.5;
    static final double SHOOTER_STABLE_SEC = 0.1;
    static final double TURRET_READY_DEG = 4.0;
    static final double INTAKE_VELOCITY = 2800;

    private CRServo leftFlower, rightFlower;
    private Servo shooterGate, kicker;

    private DcMotorEx shooter, booster, intakeMotor;

    private TurretSubsystem turret;
    private LimelightSubsystem vision;

    private DigitalChannel limitFlower;

    private Follower follower;

    // Hive Tip detection
    private boolean hiveTipDetected = false;
    private boolean hiveTipCheckActive = false;

    private final ElapsedTime hiveTipTimer = new ElapsedTime();

    private enum FlowerState {
        IDLE, GOING_UP, GOING_DOWN
    }

    private FlowerState flowerState = FlowerState.IDLE;
    private boolean flowerHomed = false;

    private double shooterTarget = 0;
    private boolean bangActive = false;
    private boolean readyTiming = false;
    private double turretError = 180;

    private String shootingStatus = "NOT STARTED";

    private final ElapsedTime flowerTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();

    private final PoseFactory p = PoseFactory.degrees();

    Pose start = p.of(
            MatchConfig.AUTO_START_X,
            MatchConfig.AUTO_START_Y,
            MatchConfig.AUTO_START_HEADING
    );

    private Pose alliancePose(double x, double y, double headingDeg) {
        return p.of(x, y, headingDeg);
    }

    private final Pose intake = alliancePose(7.4, 20, 270);
    private final Pose gardenShoot2 = alliancePose(7.4, 8, 270);

    private final Pose flower1 = alliancePose(18, 46.58, 180);
    private final Pose flower1Intake = alliancePose(10, 46.58, 180);

    private final Pose shoot3 = alliancePose(24, 128, 90);

    private final Pose flower2 = alliancePose(46.81, 123, 90);
    private final Pose flower2Shoot4 = alliancePose(46.81, 132, 90);

    private final Pose park = alliancePose(9, 120, 90);

    // ============================================================
    // DRIVE
    // ============================================================

    private Command drive(Pose from, Pose to, int timeoutMs) {
        return drive(line(from, to).linear(from, to), timeoutMs);
    }

    private Command drive(Path path, int timeoutMs) {
        return sequential(
                instant(moveTimer::reset),
                follow(follower, path)
                        .until(() -> moveTimer.milliseconds() > timeoutMs)
        );
    }

    // ============================================================
    // HIVE TIP DETECTION
    // ============================================================

    private boolean hasAudienceHiveTip() {

        if (!vision.hasValidTarget()) {
            return false;
        }

        for (LLResultTypes.FiducialResult tag
                : vision.getFiducialResults()) {

            int id = tag.getFiducialId();

            if (MatchConfig.ALLIANCE == MatchConfig.Alliance.RED) {

                if (id >= 30 && id <= 33) {
                    return true;
                }

            } else {

                if (id >= 38 && id <= 41) {
                    return true;
                }
            }
        }

        return false;
    }

    private void checkHiveTip() {
        vision.update();

        if (hasAudienceHiveTip()) {
            hiveTipDetected = true;
        }
    }

    // ============================================================
    // SHOOTING
    // ============================================================

    private Command shoot() {
        return sequential(

                instant(() -> {
                    shotTimer.reset();
                    shootingStatus = "WAITING FOR SHOOTER";
                }),

                infinite(() -> {})
                        .until(() ->
                                shooterReady()
                                        || shotTimer.seconds() >= SHOT_READY_TIMEOUT_SEC
                        ),

                conditional(
                        () -> shooterReady(),

                        sequential(
                                instant(() -> {
                                    shootingStatus = "GATE OPEN";
                                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                                    shooterGate.setPosition(GATE_OUT);
                                }),

                                waitMs(FEED_MS),

                                instant(() -> {
                                    shooterGate.setPosition(GATE_IN);
                                    shootingStatus = "SHOT COMPLETE";
                                })
                        ),

                        instant(() -> {
                            shooterGate.setPosition(GATE_IN);
                            shootingStatus = "SKIPPED - SHOOTER NOT READY";
                        })
                )
        );
    }

    // ============================================================
    // AUTONOMOUS ROUTINE
    // ============================================================

    private Command autoRoutine() {
        return sequential(

                // FIRST SHOOTING SEQUENCE
                instant(() -> {
                    setShooterVelocity(SHOT_1_VELOCITY);
                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                    hiveTipDetected = false;
                }),

                shoot(),

                // CHECK HIVE TIP AFTER SHOT 1
                instant(() -> {
                    hiveTipDetected = false;
                    hiveTipCheckActive = true;
                    hiveTipTimer.reset();
                    shootingStatus = "CHECKING HIVE TIP";
                }),

                infinite(this::checkHiveTip)
                        .until(() ->
                                hiveTipTimer.milliseconds() >= HIVE_TIP_CHECK_MS
                        ),

                instant(() -> {
                    hiveTipCheckActive = false;
                    shootingStatus = hiveTipDetected
                            ? "HIVE TIP DETECTED"
                            : "NO HIVE TIP DETECTED";
                }),

                instant(() -> setShooterVelocity(SHOT_2_VELOCITY)),

                // Move to garden.
                drive(start, intake, 3500),
                drive(intake, gardenShoot2, 2000),

                // Choose route based on Hive Tip detection.
                conditional(
                        () -> hiveTipDetected,

                        // HIVE TIP DETECTED
                        sequential(

                                instant(() -> {
                                    shootingStatus = "HIVE TIP - INTAKING GARDEN";
                                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                                }),

                                waitMs(FLOWER_PICKUP_MS),

                                instant(() -> setShooterVelocity(SHOT_3_VELOCITY)),

                                drive(gardenShoot2, shoot3, 5000),

                                shoot()
                        ),

                        // NO HIVE TIP DETECTED
                        sequential(

                                shoot(),

                                drive(gardenShoot2, intake, 2000),

                                instant(this::lowerFlower),
                                waitMs((int) (FLOWER_DOWN_TIME_SEC * 1000)),

                                drive(intake, flower1, 4000),
                                drive(flower1, flower1Intake, 2000),

                                waitMs(FLOWER_PICKUP_MS),

                                drive(
                                        line(flower1Intake, flower1).reverseTangent(),
                                        2000
                                ),

                                instant(this::lowerFlower),
                                waitMs((int) (FLOWER_DOWN_TIME_SEC * 1000)),

                                instant(() -> setShooterVelocity(SHOT_3_VELOCITY)),
                                drive(flower1, shoot3, 5000),

                                shoot()
                        )
                ),

                // FLOWER 2 SEQUENCE
                instant(() -> {
                    lowerFlower();
                    setShooterVelocity(SHOT_4_VELOCITY);
                }),

                waitMs((int) (FLOWER_DOWN_TIME_SEC * 1000)),

                drive(shoot3, flower2, 3000),
                drive(flower2, flower2Shoot4, 2000),

                shoot(),

                drive(flower2Shoot4, flower2, 2000),

                instant(() -> {
                    raiseFlower();
                    setShooterVelocity(0);
                    intakeMotor.setPower(0);
                }),

                drive(flower2, park, 5000)
        );
    }

    // ============================================================
    // INIT
    // ============================================================

    @Override
    public void init() {
        Scheduler.reset();

        leftFlower = hardwareMap.get(CRServo.class, FLOWERLEFT);
        rightFlower = hardwareMap.get(CRServo.class, FLOWERRIGHT);

        limitFlower = hardwareMap.get(DigitalChannel.class, FLOWERLIMIT);
        limitFlower.setMode(DigitalChannel.Mode.INPUT);

        shooterGate = hardwareMap.get(Servo.class, GATE);
        kicker = hardwareMap.get(Servo.class, KICKER);

        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE);

        shooter = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        booster = hardwareMap.get(DcMotorEx.class, FLYWHEELBOOSTER);

        vision = new LimelightSubsystem(hardwareMap, LIMELIGHT);

        vision.setPipeline(
                MatchConfig.ALLIANCE == MatchConfig.Alliance.RED ? 7 : 8
        );

        vision.start();

        turret = new TurretSubsystem(hardwareMap);
        turret.startHoming();

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        leftFlower.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFlower.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterGate.setDirection(Servo.Direction.FORWARD);
        kicker.setDirection(Servo.Direction.REVERSE);

        shooterGate.setPosition(GATE_IN);
        kicker.setPosition(KICKER_IN);

        shooter.setDirection(SHOOTERFW_DIRECTION);
        booster.setDirection(BOOSTER_DIRECTION);

        for (DcMotorEx m : new DcMotorEx[]{shooter, booster}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            m.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(
                            SHOOTER_P,
                            SHOOTER_I,
                            SHOOTER_D,
                            SHOOTER_F
                    )
            );
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        flowerState = FlowerState.GOING_UP;
        flowerTimer.reset();
    }

    // ============================================================
    // INIT LOOP
    // ============================================================

    @Override
    public void init_loop() {
        follower.update();

        updateFlower();
        turret.updateHoming();

        telemetry.addData("Alliance", MatchConfig.ALLIANCE);

        telemetry.addData(
                "X / Y",
                "%.2f / %.2f",
                follower.pose().x(),
                follower.pose().y()
        );

        telemetry.addData(
                "Heading",
                "%.1f",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData(
                "Flower",
                flowerHomed ? "HOMED" : flowerState
        );

        telemetry.addData("Turret Homing", turret.getHomingStatus());
        telemetry.addData("Turret Homed", turret.isHomed());

        telemetry.addData(
                "Turret Home Offset",
                "%.1f degrees",
                turret.getActiveHomeOffsetDeg()
        );

        telemetry.addData("Turret Angle", turret.getCurrentAngleDeg());
        telemetry.addData("Front Limit", turret.isMagnetTriggered());
        telemetry.addData("Rear Limit", turret.isRearLimitTriggered());

        telemetry.addData("Audience Hive Tip", "CHECKED AFTER SHOT 1");

        telemetry.addLine(
                "Wait for flower HOMED and turret DONE before pressing start"
        );

        telemetry.update();
    }

    // ============================================================
    // START
    // ============================================================

    @Override
    public void start() {
        if (turret.isHomed()) {
            schedule(autoRoutine());
        } else {
            shootingStatus = "AUTO NOT STARTED - TURRET NOT HOMED";
        }
    }

    // ============================================================
    // LOOP
    // ============================================================

    @Override
    public void loop() {
        follower.update();

        updateFlower();
        turret.updateHoming();
        updateTurretAim();
        updateShooter();

        vision.update();

        Scheduler.execute();

        telemetry.addData("Alliance", MatchConfig.ALLIANCE);

        telemetry.addData(
                "X / Y",
                "%.2f / %.2f",
                follower.pose().x(),
                follower.pose().y()
        );

        telemetry.addData(
                "Heading",
                "%.1f",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Turret error", "%.1f deg", turretError);

        telemetry.addData(
                "Flywheel target / now",
                "%.0f / %.0f",
                shooterTarget,
                Math.abs(shooter.getVelocity())
        );

        telemetry.addData("Shooter ready", shooterReady());
        telemetry.addData("Ready timer", readyTiming ? readyTimer.seconds() : 0);
        telemetry.addData("Shooting", shootingStatus);

        telemetry.addData("Turret Homing", turret.getHomingStatus());
        telemetry.addData("Turret Homed", turret.isHomed());

        telemetry.addData(
                "Turret Home Offset",
                "%.1f degrees",
                turret.getActiveHomeOffsetDeg()
        );

        telemetry.addData("Turret Angle", turret.getCurrentAngleDeg());
        telemetry.addData("Hive Tip Detected", hiveTipDetected);
        telemetry.addData("Hive Tip Check Active", hiveTipCheckActive);

        telemetry.update();
    }

    // ============================================================
    // STOP
    // ============================================================

    @Override
    public void stop() {
        intakeMotor.setPower(0);

        leftFlower.setPower(0);
        rightFlower.setPower(0);

        shooterGate.setPosition(GATE_IN);
        kicker.setPosition(KICKER_IN);

        shooter.setVelocity(0);
        booster.setVelocity(0);

        turret.stop();
        vision.stop();
    }

    // ============================================================
    // TURRET ODOMETRY AIM
    // ============================================================

    private void updateTurretAim() {

        if (!turret.isHomed()) {
            turret.stop();
            return;
        }

        double x = follower.pose().x();
        double y = follower.pose().y();

        double heading = Math.toDegrees(
                follower.pose().heading()
        );

        boolean far = y > FIELD_MID_Y;

        double hiveX;
        double hiveY;

        if (MatchConfig.ALLIANCE == MatchConfig.Alliance.RED) {
            hiveX = far ? HIVE_FAR_X : HIVE_AUDIENCE_X;
            hiveY = far ? HIVE_FAR_Y : HIVE_AUDIENCE_Y;
        } else {
            hiveX = far ? HIVE_FAR_X : HIVE_AUDIENCE_X;
            hiveY = far ? HIVE_FAR_Y : HIVE_AUDIENCE_Y;
        }

        double bearing = Math.toDegrees(
                Math.atan2(hiveY - y, hiveX - x)
        );

        double wanted =
                AngleUnit.normalizeDegrees(heading - bearing)
                        + TURRET_TRIM_DEG;

        wanted = Range.clip(
                wanted,
                MIN_ANGLE_DEG,
                MAX_ANGLE_DEG
        );

        turret.setTargetAngle(wanted);
        turret.holdTargetAngle();

        turretError = Math.abs(
                wanted - turret.getCurrentAngleDeg()
        );
    }

    // ============================================================
    // FLOWER
    // ============================================================

    private void lowerFlower() {
        flowerState = FlowerState.GOING_DOWN;
        flowerTimer.reset();
    }

    private void raiseFlower() {
        flowerState = FlowerState.GOING_UP;
        flowerTimer.reset();
    }

    private void updateFlower() {
        double power = 0;

        if (flowerState == FlowerState.GOING_UP) {

            if (limitFlower.getState() == FLOWER_LIMIT_PRESSED_STATE) {
                flowerHomed = true;
                flowerState = FlowerState.IDLE;

            } else if (flowerTimer.seconds() >= FLOWER_UP_TIMEOUT_SEC) {
                flowerState = FlowerState.IDLE;

            } else {
                power = FLOWER_UP_POWER;
            }

        } else if (flowerState == FlowerState.GOING_DOWN) {

            if (flowerTimer.seconds() >= FLOWER_DOWN_TIME_SEC) {
                flowerState = FlowerState.IDLE;

            } else {
                power = FLOWER_DOWN_POWER;
            }
        }

        leftFlower.setPower(power);
        rightFlower.setPower(power);
    }

    // ============================================================
    // SHOOTER
    // ============================================================

    private void setShooterVelocity(double velocity) {
        shooterTarget = velocity;
        bangActive = false;
        readyTiming = false;
    }

    private void updateShooter() {

        if (shooterTarget <= 0) {
            readyTiming = false;

            shooter.setVelocity(0);
            booster.setVelocity(0);
            return;
        }

        double now = Math.abs(shooter.getVelocity());

        if (now < shooterTarget - BANG_ENTER) {
            bangActive = true;

        } else if (now > shooterTarget - BANG_EXIT) {
            bangActive = false;
        }

        if (bangActive) {
            shooter.setPower(1.0);
            booster.setPower(1.0);

        } else {
            shooter.setVelocity(shooterTarget);
            booster.setVelocity(shooterTarget);
        }

        if (Math.abs(now - shooterTarget) > SHOOTER_RGB_TOLERANCE) {
            readyTiming = false;

        } else if (!readyTiming) {
            readyTimer.reset();
            readyTiming = true;
        }
    }

    private boolean shooterReady() {
        return readyTiming &&
                readyTimer.seconds() >= SHOOTER_STABLE_SEC;
    }
}
