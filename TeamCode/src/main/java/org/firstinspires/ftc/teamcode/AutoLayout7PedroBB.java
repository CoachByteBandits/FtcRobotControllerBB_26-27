package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "ALayout7PedroBB", group = "Linear OPMODE")
public class AutoLayout7PedroBB extends OpMode {

    // ---------------- MECHANISM HARDWARE ----------------

    private CRServo leftFlower;
    private CRServo rightFlower;
    private Servo shooterGate;
    private DcMotorEx shooter;
    private DcMotorEx intakeMotor;
    private DigitalChannel limitSwitch;

    private Follower follower;

    // ---------------- SHOOTER PIDF ----------------

    private final double P = 1.75;
    private final double I = 0.005;
    private final double D = 0.025;
    private final double F = 13.5;

    private static final double BANG_ENTER = 150.0;
    private static final double BANG_EXIT = 80.0;

    private static final double SHOOTER_READY_TOLERANCE = 25.0;
    private static final double SHOOTER_READY_STABLE_SEC = 0.20;

    // Max time to wait for the flywheel before giving up.
    private static final double SHOOTER_READY_TIMEOUT_SEC = 3.5;

    // Gate-open feed times.
    private static final int FIRST_FEED_MS = 3500;
    private static final int SECOND_FEED_MS = 3500;   // flywheel is already spinning

    static final double FIRST_SHOT_VELOCITY = 1170;
    static final double SECOND_SHOT_VELOCITY = 1160;

    static final double GATE_OUT = 0.185;
    static final double GATE_IN = 0.0;

    // ---------------- FLOWER ----------------

    static final double FLOWER_UP_POWER = -0.8;
    static final double FLOWER_UP_TIMEOUT_SEC = 3.0;

    // ---------------- FIELD / TIMING ----------------

    private static final int PATH_TIMEOUT_MS = 3500;
    private static final int PARK_TIMEOUT_MS = 7000;

    private final ElapsedTime homeTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime shooterReadyTimer = new ElapsedTime();

    private double shooterTargetVelocity = 0;

    private boolean bangActive = false;
    private boolean shooterReadyTiming = false;
    private boolean homingDone = false;
    private boolean homingFailed = false;

    // ---------------- POSES ----------------

    private final PoseFactory p = PoseFactory.degrees();

    // First shot is taken from the start pose, so it needs no path.
    private final Pose startPose        = p.of(56, 8, 270);
    private final Pose intakeTilePose   = p.of(10, 15, 270);
    private final Pose intakeGardenPose = p.of(10, 10, 270);
    private final Pose secondShotPose   = p.of(24, 24, -135);
    private final Pose parkPose         = p.of(10, 95, 90);

    // ---------------- PATHS ----------------

    private Path toIntakeTile() {
        return line(startPose, intakeTilePose)
                .linear(startPose, intakeTilePose);
    }

    private Path toIntakeGarden() {
        return line(intakeTilePose, intakeGardenPose)
                .linear(intakeTilePose, intakeGardenPose);
    }

    private Path toSecondShot() {
        return line(intakeGardenPose, secondShotPose)
                .linear(intakeGardenPose, secondShotPose);
    }

    private Path toPark() {
        return line(secondShotPose, parkPose)
                .linear(secondShotPose, parkPose);
    }

    // ---------------- COMMAND HELPERS ----------------

    private Command drive(Path path) {
        return drive(path, PATH_TIMEOUT_MS);
    }

    private Command drive(Path path, int timeoutMs) {
        return sequential(
                instant(moveTimer::reset),
                follow(follower, path)
                        .until(() -> moveTimer.milliseconds() > timeoutMs)
        );
    }

    // Wait for shooter readiness, then feed balls.
    private Command shootAllWhenReady(int feedMs) {
        return sequential(
                instant(moveTimer::reset),

                infinite(() -> { }).until(() ->
                        shooterAtTargetStable()
                                || moveTimer.seconds() >= SHOOTER_READY_TIMEOUT_SEC),

                conditional(
                        this::shooterAtTargetStable,

                        sequential(
                                instant(() -> {
                                    intakeMotor.setVelocity(2800);
                                    shooterGate.setPosition(GATE_OUT);
                                }),

                                waitMs(feedMs),

                                instant(() -> shooterGate.setPosition(GATE_IN))
                        ),

                        instant(() -> shooterGate.setPosition(GATE_IN))
                )
        );
    }

    // ---------------- SHOOTER CONTROLLER ----------------

    private void updateShooterController() {

        if (shooterTargetVelocity <= 0) {
            bangActive = false;
            shooterReadyTiming = false;
            shooter.setVelocity(0);
            return;
        }

        double velocityNow = Math.abs(shooter.getVelocity());

        if (velocityNow < shooterTargetVelocity - BANG_ENTER) {
            bangActive = true;
        } else if (velocityNow > shooterTargetVelocity - BANG_EXIT) {
            bangActive = false;
        }

        if (bangActive) {
            shooter.setPower(1.0);
        } else {
            shooter.setVelocity(shooterTargetVelocity);
        }

        boolean withinTolerance =
                Math.abs(velocityNow - shooterTargetVelocity)
                        <= SHOOTER_READY_TOLERANCE;

        if (withinTolerance) {
            if (!shooterReadyTiming) {
                shooterReadyTimer.reset();
                shooterReadyTiming = true;
            }
        } else {
            shooterReadyTiming = false;
        }
    }

    private boolean shooterAtTargetStable() {
        return shooterReadyTiming
                && shooterReadyTimer.seconds() >= SHOOTER_READY_STABLE_SEC;
    }

    // ---------------- FLOWER HOMING (runs during INIT) ----------------

    private void updateFlowerHoming() {

        if (homingDone) {
            return;
        }

        if (limitSwitch.getState()
                || homeTimer.seconds() > FLOWER_UP_TIMEOUT_SEC) {
            leftFlower.setPower(0);
            rightFlower.setPower(0);
            homingDone = true;
        } else {
            leftFlower.setPower(FLOWER_UP_POWER);
            rightFlower.setPower(FLOWER_UP_POWER);
        }
    }

    private String homingStatus() {
        if (!homingDone) {
            return "RUNNING";
        }
        return limitSwitch.getState() ? "DONE" : "FAILED";
    }

    // ---------------- AUTONOMOUS ROUTINE ----------------

    private Command autoRoutine() {
        return conditional(
                () -> limitSwitch.getState(),
                mainRoutine(),
                instant(() -> homingFailed = true)
        );
    }

    private Command mainRoutine() {
        return sequential(

                // ---- FIRST SHOT (1170, flywheel warmed up in INIT) ----

                instant(() -> {
                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_IN);
                }),

                shootAllWhenReady(FIRST_FEED_MS),

                // ---- INTAKE ----

                instant(() -> {
                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_IN);
                }),

                drive(toIntakeTile()),
                drive(toIntakeGarden()),

                // ---- SECOND SHOT (1160, flywheel never stopped) ----

                drive(toSecondShot()),

                instant(() -> setShooterVelocity(SECOND_SHOT_VELOCITY)),

                shootAllWhenReady(SECOND_FEED_MS),

                // ---- PARK ----

                drive(toPark(), PARK_TIMEOUT_MS),

                // ---- STOP INTAKE ----

                instant(() -> {
                    intakeMotor.setVelocity(0);
                    intakeMotor.setPower(0.0);
                })
        );
    }

    // ---------------- OPMODE INITIALIZATION ----------------

    @Override
    public void init() {

        Scheduler.reset();

        leftFlower = hardwareMap.get(CRServo.class, "leftFlower");
        rightFlower = hardwareMap.get(CRServo.class, "rightFlower");

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooterGate = hardwareMap.get(Servo.class, "shooterGate");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        limitSwitch = hardwareMap.get(DigitalChannel.class, "flowerLimit");
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);

        // INTAKE SETUP

        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // SHOOTER SETUP

        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );

        // FLOWER DIRECTIONS

        leftFlower.setDirection(CRServo.Direction.REVERSE);
        rightFlower.setDirection(CRServo.Direction.FORWARD);

        // SHOOTER GATE

        shooterGate.setDirection(Servo.Direction.FORWARD);
        shooterGate.setPosition(GATE_IN);

        // PEDRO INITIALIZATION

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // WARM UP FLYWHEEL AND START FLOWER HOMING (both run in init_loop)

        setShooterVelocity(FIRST_SHOT_VELOCITY);
        homeTimer.reset();
    }

    // ---------------- INIT LOOP ----------------

    @Override
    public void init_loop() {

        follower.update();
        updateShooterController();
        updateFlowerHoming();

        telemetry.addLine("Start Robot Parallel to Hive");
        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());

        telemetry.addData(
                "Heading",
                "%.1f",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData(
                "Flower Limit",
                limitSwitch.getState() ? "PRESSED" : "NOT PRESSED"
        );

        telemetry.addData("Homing", homingStatus());

        addShooterTelemetry();
        telemetry.update();
    }

    // ---------------- START ----------------

    @Override
    public void start() {

        // If START was pressed while homing was still running, stop the servos
        // (init_loop no longer runs, so nothing else would stop them).
        leftFlower.setPower(0);
        rightFlower.setPower(0);
        homingDone = true;

        schedule(autoRoutine());
    }

    // ---------------- MAIN LOOP ----------------

    @Override
    public void loop() {

        follower.update();

        Scheduler.execute();

        updateShooterController();

        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());

        telemetry.addData(
                "Heading",
                "%.1f",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Follower Mode", follower.mode());

        if (homingFailed) {
            telemetry.addLine(
                    "Flower did not reach the limit switch. Autonomous stopped for safety."
            );
        }

        addShooterTelemetry();
        telemetry.update();
    }

    // ---------------- STOP ----------------

    @Override
    public void stop() {

        intakeMotor.setPower(0);

        leftFlower.setPower(0);
        rightFlower.setPower(0);

        shooterGate.setPosition(GATE_IN);

        setShooterVelocity(0);
    }

    // ---------------- SHOOTER HELPERS / TELEMETRY ----------------

    private void setShooterVelocity(double velocity) {

        shooterTargetVelocity = velocity;

        bangActive = false;
        shooterReadyTiming = false;

        shooterReadyTimer.reset();

        if (velocity <= 0) {
            shooter.setVelocity(0);
        }
    }

    private void addShooterTelemetry() {

        double actualVelocity = shooter.getVelocity();

        telemetry.addData(
                "Shooter Target",
                "%.0f ticks/sec",
                shooterTargetVelocity
        );

        telemetry.addData(
                "Shooter Actual",
                "%.0f ticks/sec",
                actualVelocity
        );

        telemetry.addData(
                "Shooter Error",
                "%.0f ticks/sec",
                shooterTargetVelocity - actualVelocity
        );

        telemetry.addData(
                "Shooter Control",
                bangActive ? "BANG - FULL POWER" : "PIDF HOLD"
        );

        telemetry.addData(
                "Shooter At Speed",
                shooterAtTargetStable() ? "YES" : "WAITING"
        );
    }
}