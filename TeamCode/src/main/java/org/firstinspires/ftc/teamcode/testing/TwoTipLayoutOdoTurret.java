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
import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MatchConfig;

@Autonomous(name = "TwoTipLayoutOdoTurret", group = "Linear OPMODE")
public class TwoTipLayoutOdoTurret extends OpMode {

    static final double SHOT_1_VELOCITY = 1180;
    static final double SHOT_2_VELOCITY = 1185;
    static final double SHOT_3_VELOCITY = 1170;
    static final double SHOT_4_VELOCITY = 1180;

    static final int FEED_MS = 3500;
    static final int FLOWER_PICKUP_MS = 700;

    static final double SHOT_READY_TIMEOUT_SEC = 3.0;
    static final double SHOOTER_STABLE_SEC = 0.20;
    static final double TURRET_READY_DEG = 4.0;
    static final double INTAKE_VELOCITY = 2800;

    private CRServo leftFlower, rightFlower;
    private Servo shooterGate, kicker;

    private DcMotorEx shooter, booster, intakeMotor, turretMotor;
    private DigitalChannel limitFlower;
    private MagnetLimitSubsystem turretLimit;
    private Follower follower;

    private enum FlowerState {
        IDLE, GOING_UP, GOING_DOWN
    }

    private FlowerState flowerState = FlowerState.IDLE;
    private boolean flowerHomed = false;

    private enum HomeState {
        RIGHT, LEFT, BACKOFF, FINAL_APPROACH, DONE, FAILED
    }

    private HomeState turretHome = HomeState.RIGHT;

    private int homingStartPosition = 0;
    private int backoffTicks = 0;

    private double shooterTarget = 0;
    private boolean bangActive = false;
    private boolean readyTiming = false;
    private double turretError = 180;

    private String shootingStatus = "NOT STARTED";

    private final ElapsedTime flowerTimer = new ElapsedTime();
    private final ElapsedTime turretTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();

    private final PoseFactory p = PoseFactory.degrees();

    // Starting pose is configured separately in MatchConfig.
    Pose start = p.of(
            MatchConfig.AUTO_START_X,
            MatchConfig.AUTO_START_Y,
            MatchConfig.AUTO_START_HEADING
    );

    // Converts the original RED route into its BLUE-side mirror.
    // Field width = 144 inches, centerline = x 72.
    private Pose alliancePose(double x, double y, double headingDeg) {

        if (MatchConfig.ALLIANCE == MatchConfig.Alliance.RED) {
            return p.of(x, y, headingDeg);
        }

        double blueX = 144.0 - x;
        double blueY = y;
        double blueHeading = 180.0 - headingDeg;

        return p.of(blueX, blueY, blueHeading);
    }

    // Alliance-adjusted autonomous route.
    private final Pose intake = alliancePose(7.4, 15, 270);
    private final Pose gardenShoot2 = alliancePose(7.4, 8, 270);

    private final Pose flower1 = alliancePose(14.57, 46.58, 180);
    private final Pose flower1Intake = alliancePose(10, 46.58, 180);

    private final Pose shoot3 = alliancePose(24, 128, 90);

    private final Pose flower2 = alliancePose(46.81, 125, 90);
    private final Pose flower2Shoot4 = alliancePose(46.81, 132, 90);

    private final Pose park = alliancePose(9, 120, 90);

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

    private Command shoot() {
        return sequential(
                instant(() -> {
                    shotTimer.reset();
                    shootingStatus = "WAITING FOR SHOOTER AND TURRET";
                }),

                infinite(() -> { })
                        .until(() ->
                                (shooterReady() && turretReady())
                                        || shotTimer.seconds() >= SHOT_READY_TIMEOUT_SEC
                        ),

                conditional(
                        () -> shooterReady() && turretReady(),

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

                        instant(() ->
                                shootingStatus = "SKIPPED - SHOOTER OR TURRET NOT READY"
                        )
                )
        );
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> {
                    setShooterVelocity(SHOT_1_VELOCITY);
                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                }),

                shoot(),

                instant(() -> setShooterVelocity(SHOT_2_VELOCITY)),

                drive(start, intake, 3500),
                drive(intake, gardenShoot2, 2000),

                shoot(),

                instant(this::lowerFlower),
                waitMs((int) (FLOWER_DOWN_TIME_SEC * 1000)),

                drive(gardenShoot2, flower1, 4000),
                drive(flower1, flower1Intake, 2000),

                waitMs(FLOWER_PICKUP_MS),

                drive(line(flower1Intake, flower1).reverseTangent(), 2000),

                instant(() -> {
                    raiseFlower();
                    setShooterVelocity(SHOT_3_VELOCITY);
                }),

                drive(flower1, shoot3, 5000),

                shoot(),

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
        turretMotor = hardwareMap.get(DcMotorEx.class, TURRETSPIN);

        shooter = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        booster = hardwareMap.get(DcMotorEx.class, FLYWHEELBOOSTER);

        turretLimit = new MagnetLimitSubsystem(
                hardwareMap,
                TURRETFRONTLIMIT
        );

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

        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turretMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        flowerState = FlowerState.GOING_UP;

        flowerTimer.reset();
        turretTimer.reset();
    }

    @Override
    public void init_loop() {
        follower.update();
        updateFlower();
        updateTurretHoming();

        telemetry.addData("Alliance", MatchConfig.ALLIANCE);

        telemetry.addData("X / Y", "%.2f / %.2f",
                follower.pose().x(), follower.pose().y());

        telemetry.addData("Heading", "%.1f",
                Math.toDegrees(follower.pose().heading()));

        telemetry.addData("Flower",
                flowerHomed ? "HOMED" : flowerState);

        telemetry.addData("Turret homing", turretHome);

        telemetry.addLine(
                "Wait for flower HOMED and turret DONE before pressing start"
        );

        telemetry.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();

        Scheduler.execute();

        updateFlower();
        updateTurretHoming();
        updateTurretAim();
        updateShooter();

        telemetry.addData("Alliance", MatchConfig.ALLIANCE);

        telemetry.addData("X / Y", "%.2f / %.2f",
                follower.pose().x(), follower.pose().y());

        telemetry.addData("Heading", "%.1f",
                Math.toDegrees(follower.pose().heading()));

        telemetry.addData("Turret error", "%.1f deg", turretError);

        telemetry.addData("Flywheel target / now", "%.0f / %.0f",
                shooterTarget, Math.abs(shooter.getVelocity()));

        telemetry.addData("Shooting", shootingStatus);
        telemetry.addData("Turret homing", turretHome);

        telemetry.update();
    }

    @Override
    public void stop() {
        intakeMotor.setPower(0);
        leftFlower.setPower(0);
        rightFlower.setPower(0);

        shooterGate.setPosition(GATE_IN);

        shooter.setVelocity(0);
        booster.setVelocity(0);

        turretMotor.setPower(0);
    }

    private void updateTurretHoming() {
        if (turretHome == HomeState.DONE ||
                turretHome == HomeState.FAILED) {
            return;
        }

        int position = turretMotor.getCurrentPosition();

        int maxTicks = (int) Math.round(
                SEARCH_DEG * TICKS_PER_DEGREE
        );

        backoffTicks = (int) Math.round(
                HOMING_BACKOFF_DEG * TICKS_PER_DEGREE
        );

        boolean triggered = turretLimit.isTriggered();

        boolean timedOut = turretTimer.seconds() > HOMING_TIMEOUT;

        if (turretHome == HomeState.RIGHT) {
            if (triggered) {
                turretMotor.setPower(0);
                homingStartPosition = position;
                turretHome = HomeState.BACKOFF;
                turretTimer.reset();

            } else if (position >= maxTicks || timedOut) {
                turretHome = HomeState.LEFT;
                turretTimer.reset();

            } else {
                turretMotor.setPower(HOMING_POWER);
            }
        }

        else if (turretHome == HomeState.LEFT) {
            if (triggered) {
                turretMotor.setPower(0);
                homingStartPosition = position;
                turretHome = HomeState.BACKOFF;
                turretTimer.reset();

            } else if (position <= -maxTicks || timedOut) {
                turretMotor.setPower(0);
                turretHome = HomeState.FAILED;

            } else {
                turretMotor.setPower(-HOMING_POWER);
            }
        }

        else if (turretHome == HomeState.BACKOFF) {
            int targetPosition = homingStartPosition - backoffTicks;

            if (!triggered && position <= targetPosition) {
                turretMotor.setPower(0);
                turretHome = HomeState.FINAL_APPROACH;
                turretTimer.reset();

            } else if (timedOut) {
                turretMotor.setPower(0);
                turretHome = HomeState.FAILED;

            } else {
                turretMotor.setPower(-HOMING_POWER);
            }
        }

        else if (turretHome == HomeState.FINAL_APPROACH) {
            if (triggered) {
                turretMotor.setPower(0);

                turretMotor.setMode(
                        DcMotor.RunMode.STOP_AND_RESET_ENCODER
                );

                turretMotor.setTargetPosition(0);

                turretMotor.setMode(
                        DcMotor.RunMode.RUN_TO_POSITION
                );

                turretMotor.setPower(MANUAL_POWER);

                turretHome = HomeState.DONE;

            } else if (timedOut || position >= maxTicks) {
                turretMotor.setPower(0);
                turretHome = HomeState.FAILED;

            } else {
                turretMotor.setPower(HOMING_POWER);
            }
        }
    }

    private void updateTurretAim() {
        if (turretHome != HomeState.DONE) return;

        double x = follower.pose().x();
        double y = follower.pose().y();

        double heading = Math.toDegrees(
                follower.pose().heading()
        );

        boolean far = y > FIELD_MID_Y;

        // Select target coordinates for the configured alliance.
        double hiveX;
        double hiveY;

        if (MatchConfig.ALLIANCE == MatchConfig.Alliance.RED) {
            hiveX = far ? RED_FAR_X : RED_AUDIENCE_X;
            hiveY = far ? RED_FAR_Y : RED_AUDIENCE_Y;
        } else {
            hiveX = far ? BLUE_FAR_X : BLUE_AUDIENCE_X;
            hiveY = far ? BLUE_FAR_Y : BLUE_AUDIENCE_Y;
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

        turretMotor.setTargetPosition(
                (int) Math.round(
                        (wanted - HOME_ANGLE_DEG)
                                * TICKS_PER_DEGREE
                )
        );

        turretMotor.setPower(ODO_AIM_POWER);

        double current =
                turretMotor.getCurrentPosition()
                        / TICKS_PER_DEGREE
                        + HOME_ANGLE_DEG;

        turretError = Math.abs(wanted - current);
    }

    private boolean turretReady() {
        return turretHome == HomeState.DONE
                && turretError <= TURRET_READY_DEG;
    }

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