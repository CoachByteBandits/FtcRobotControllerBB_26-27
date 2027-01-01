
package org.firstinspires.ftc.teamcode.testing;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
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

    // ============================================================
    // SETTINGS
    // ============================================================

    static final double PARK_CUTOFF_SEC = 30.0;

    static final double SHOT_1_VELOCITY = 1160;
    static final double SHOT_2_VELOCITY = 1180;
    static final double SHOT_3_VELOCITY = 1160;
    static final double SHOT_4_VELOCITY = 1160;

    static final double SHOT_1_GATE_THRESHOLD = 1120;
    static final double SHOT_2_GATE_THRESHOLD = 1150;
    static final double SHOT_3_GATE_THRESHOLD = 1150;
    static final double SHOT_4_GATE_THRESHOLD = 1150;

    static final int FEED_MS = 2500;
    static final int FLOWER_PICKUP_MS = 500;

    static final double SHOT_READY_TIMEOUT_SEC = 2.5;
    static final double SHOOTER_STABLE_SEC = 0.1;
    static final double TURRET_READY_DEG = 4.0;
    static final double INTAKE_VELOCITY = 2800;

    // Flywheel stall detection
    static final double STALL_RANGE_RPM = 20.0;
    static final double STALL_DETECT_SEC = 0.5;

    // ============================================================
    // HARDWARE
    // ============================================================

    private CRServo leftFlower, rightFlower;
    private Servo shooterGate, kicker;

    private DcMotorEx shooter, booster, intakeMotor;

    private TurretSubsystem turret;
    private LimelightSubsystem limelight;

    private DigitalChannel limitFlower;
    private Follower follower;

    private enum FlowerState {
        IDLE, GOING_UP, GOING_DOWN
    }

    private FlowerState flowerState = FlowerState.IDLE;
    private boolean flowerHomed = false;

    private double shooterTarget = 0;
    private double shooterGateThreshold = 1120;

    private boolean bangActive = false;
    private boolean readyTiming = false;
    private double turretError = 180;

    private String shootingStatus = "NOT STARTED";

    // Remembers whether the hive was detected as tipped
    private boolean hiveTippedDetected = false;

    private final ElapsedTime flowerTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();

    // Stall detection variables
    private final ElapsedTime stallTimer = new ElapsedTime();

    private double stallMinVelocity = 0;
    private double stallMaxVelocity = 0;

    private boolean checkingStall = false;
    private boolean gateOpenedByStall = false;
    private boolean gateOpenedBySpeed = false;

    private final PoseFactory p = PoseFactory.degrees();

    Pose start = p.of(
            MatchConfig.AUTO_START_X,
            MatchConfig.AUTO_START_Y,
            MatchConfig.AUTO_START_HEADING
    );

    private Pose alliancePose(double x, double y, double headingDeg) {
        return p.of(x, y, headingDeg);
    }

    private final Pose intake = alliancePose(25, 8, 180);
    private final Pose gardenShoot2 = alliancePose(5.3, 8, 180);

    private final Pose flower1 = alliancePose(18, 46.58, 180);
    private final Pose flower1Intake = alliancePose(10, 46.58, 180);

    private final Pose shoot3 = alliancePose(24, 128, 90);

    private final Pose flower2 = alliancePose(46.81, 123, 90);
    private final Pose flower2Shoot4 = alliancePose(46.81, 131, 90);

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
    // FLYWHEEL STALL DETECTION
    // ============================================================

    private void resetStallDetection() {
        double velocity = Math.abs(shooter.getVelocity());

        stallMinVelocity = velocity;
        stallMaxVelocity = velocity;

        stallTimer.reset();
        checkingStall = true;
    }

    private boolean shooterStalled() {
        if (!checkingStall) {
            return false;
        }

        double velocity = Math.abs(shooter.getVelocity());

        stallMinVelocity = Math.min(stallMinVelocity, velocity);
        stallMaxVelocity = Math.max(stallMaxVelocity, velocity);

        if (stallMaxVelocity - stallMinVelocity > STALL_RANGE_RPM) {
            resetStallDetection();
            return false;
        }

        return stallTimer.seconds() >= STALL_DETECT_SEC;
    }

    // ============================================================
    // SHOOTING
    // ============================================================

    private Command shoot() {
        return sequential(

                instant(() -> {
                    shotTimer.reset();

                    resetStallDetection();

                    gateOpenedByStall = false;
                    gateOpenedBySpeed = false;

                    shootingStatus = "WAITING FOR SHOOTER";
                }),

                infinite(() -> {})
                        .until(() -> {

                            if (shooterGateReady()) {
                                gateOpenedBySpeed = true;
                                return true;
                            }

                            if (shooterStalled()) {
                                gateOpenedByStall = true;
                                return true;
                            }

                            return shotTimer.seconds()
                                    >= SHOT_READY_TIMEOUT_SEC;
                        }),

                // Open gate
                instant(() -> {

                    checkingStall = false;

                    if (gateOpenedByStall) {
                        shootingStatus = "GATE OPEN - FLYWHEEL STALLED";

                    } else if (gateOpenedBySpeed) {
                        shootingStatus = "GATE OPEN - SHOOTER READY";

                    } else {
                        shootingStatus = "GATE OPEN - TIMEOUT";
                    }

                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                    shooterGate.setPosition(GATE_OUT);
                }),

                waitMs(FEED_MS),

                instant(() -> {
                    shooterGate.setPosition(GATE_IN);
                    shootingStatus = "SHOT COMPLETE";
                })
        );
    }

    // ============================================================
    // AUTONOMOUS ROUTINE
    // ============================================================

    private Command autoRoutine() {
        return sequential(

                // ====================================================
                // SHOT 1
                // ====================================================

                instant(() -> {
                    setShotVelocity(
                            SHOT_1_VELOCITY,
                            SHOT_1_GATE_THRESHOLD
                    );

                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                }),

                shoot(),

                // ====================================================
                // PREPARE FOR GARDEN 2
                // ====================================================

                instant(() -> {
                    // Reset detection before starting the Garden 2 drive
                    hiveTippedDetected = false;

                    setShotVelocity(
                            SHOT_2_VELOCITY,
                            SHOT_2_GATE_THRESHOLD
                    );
                }),

                // Limelight keeps updating while these paths run
                drive(start, intake, 2500),
                drive(intake, gardenShoot2, 2000),

                // ====================================================
                // CHECK LIMELIGHT AND CHOOSE ROUTE
                // ====================================================

                lazy(() -> {

                    if (hiveTippedDetected) {

                        shootingStatus = "HIVE TIPPED - SKIPPING SHOT 2";

                        // Skip Shot 2 completely.
                        // Take those balls directly to Shoot 3.

                        return sequential(

                                instant(() -> setShotVelocity(
                                        SHOT_3_VELOCITY,
                                        SHOT_3_GATE_THRESHOLD
                                )),

                                drive(gardenShoot2, shoot3, 3500)
                        );

                    } else {

                        shootingStatus = "HIVE NOT TIPPED - NORMAL SHOT 2";

                        // ====================================================
                        // NORMAL SHOT 2 AND FLOWER 1 ROUTE
                        // ====================================================

                        return sequential(

                                // Shoot Shot 2 normally
                                shoot(),

                                // Return to intake
                                drive(gardenShoot2, intake, 2000),

                                // Lower flower
                                instant(this::lowerFlower),
                                waitMs((int)(FLOWER_DOWN_TIME_SEC * 1000)),

                                // First flower intake
                                drive(intake, flower1, 3000),
                                drive(flower1, flower1Intake, 2000),

                                waitMs(FLOWER_PICKUP_MS),

                                // Return to flower1
                                drive(
                                        line(flower1Intake, flower1).reverseTangent(),
                                        2000
                                ),

                                // Lower flower
                                instant(this::lowerFlower),
                                waitMs((int)(FLOWER_DOWN_TIME_SEC * 1000)),

                                // Set Shot 3 velocity
                                instant(() -> setShotVelocity(
                                        SHOT_3_VELOCITY,
                                        SHOT_3_GATE_THRESHOLD
                                )),

                                drive(flower1, shoot3, 3500)
                        );
                    }
                }),

                // ====================================================
                // SHOT 3
                // ====================================================

                shoot(),

                // ====================================================
                // SECOND FLOWER AND SHOT 4 SETUP
                // ====================================================

                instant(() -> {
                    lowerFlower();

                    setShotVelocity(
                            SHOT_4_VELOCITY,
                            SHOT_4_GATE_THRESHOLD
                    );
                }),

                waitMs((int)(FLOWER_DOWN_TIME_SEC * 1000)),

                // Flower intake 2 - no shooting here
                drive(shoot3, flower2, 2500),

                // Move into flower intake position
                drive(flower2, flower2Shoot4, 2000),

                // Immediately back out
                drive(flower2Shoot4, flower2, 2000),

                // Return directly to Shoot 3
                drive(flower2, shoot3, 3000),

                // Shoot all remaining pollen at Shoot 3
                shoot(),

                // Prepare for normal parking
                instant(() -> {
                    raiseFlower();
                    setShooterVelocity(0);
                    intakeMotor.setPower(0);
                })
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

        turret = new TurretSubsystem(hardwareMap);
        turret.startHoming();

        // Initialize Limelight
        limelight = new LimelightSubsystem(hardwareMap, "limelight");
        limelight.start();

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

        telemetry.addLine(
                "Wait for flower HOMED and turret DONE before pressing start"
        );

        telemetry.update();
    }

    // ============================================================
    // START AND PARK CUTOFF
    // ============================================================

    @Override
    public void start() {
        if (turret.isHomed()) {

            autoTimer.reset();

            hiveTippedDetected = false;

            schedule(
                    sequential(

                            // Normal autonomous until 30 seconds
                            autoRoutine().until(
                                    () -> autoTimer.seconds() >= PARK_CUTOFF_SEC
                            ),

                            // Stop scoring mechanisms
                            instant(() -> {
                                shooterGate.setPosition(GATE_IN);
                                kicker.setPosition(KICKER_IN);

                                setShooterVelocity(0);
                                intakeMotor.setPower(0);

                                raiseFlower();

                                shootingStatus = "TIME LIMIT - PARKING";
                            }),

                            // Park from current position
                            lazy(() -> drive(follower.pose(), park, 5000))
                    )
            );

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

        // ========================================================
        // UPDATE LIMELIGHT CONTINUOUSLY
        // ========================================================

        limelight.update();

        // Latch detection so it stays true once detected
        if (limelight.isHiveTipped()) {
            hiveTippedDetected = true;
        }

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

        telemetry.addData("Autonomous Time", "%.2f", autoTimer.seconds());
        telemetry.addData("Park Cutoff", PARK_CUTOFF_SEC);

        telemetry.addData("Turret error", "%.1f deg", turretError);

        telemetry.addData(
                "Flywheel target / now",
                "%.0f / %.0f",
                shooterTarget,
                Math.abs(shooter.getVelocity())
        );

        telemetry.addData("Shooter ready", shooterReady());
        telemetry.addData("Gate threshold", shooterGateThreshold);
        telemetry.addData("Gate ready", shooterGateReady());

        telemetry.addData(
                "Flywheel speed range",
                "%.1f RPM",
                stallMaxVelocity - stallMinVelocity
        );

        telemetry.addData(
                "Stall timer",
                checkingStall ? stallTimer.seconds() : 0
        );

        telemetry.addData("Shooting", shootingStatus);

        telemetry.addData("Hive Tipped Detected", hiveTippedDetected);
        telemetry.addData("Limelight Hive Tipped", limelight.isHiveTipped());

        telemetry.addData("Turret Homing", turret.getHomingStatus());
        telemetry.addData("Turret Homed", turret.isHomed());

        telemetry.addData(
                "Turret Home Offset",
                "%.1f degrees",
                turret.getActiveHomeOffsetDeg()
        );

        telemetry.addData("Turret Angle", turret.getCurrentAngleDeg());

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

        // Stop Limelight
        limelight.stop();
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

    private void setShotVelocity(double velocity, double gateThreshold) {
        shooterGateThreshold = gateThreshold;
        setShooterVelocity(velocity);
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

    private boolean shooterGateReady() {
        double currentVelocity = Math.abs(shooter.getVelocity());

        return shooterReady() ||
                currentVelocity >= shooterGateThreshold;
    }
}
