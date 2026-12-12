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
    private final double I = 0.00;
    private final double D = 0.03;
    private final double F = 13.5;

    private static final double BANG_ENTER = 150.0;
    private static final double BANG_EXIT = 80.0;

    private static final double SHOOTER_READY_TOLERANCE = 25.0;
    private static final double SHOOTER_READY_STABLE_SEC = 0.20;

    // Max time to wait for the flywheel before giving up.
    // The flywheel now starts from 0 AFTER start, so this must cover the full spin-up.
    private static final double SHOOTER_READY_TIMEOUT_SEC = 4.5;

    // Gate-open feed times.
    private static final int FIRST_FEED_MS = 3500;
    private static final int SECOND_FEED_MS = 3000;   // flywheel is already spinning

    static final double FIRST_SHOT_VELOCITY = 1190;
    static final double SECOND_SHOT_VELOCITY = 1190;

    static final double GATE_OUT = 0.185;
    static final double GATE_IN = 0.0;

    int GateOpened = 0; // Test Variable. Delete after test.

    // ---------------- FLOWER (same values as the TeleOp) ----------------

    static final double FLOWER_UP_POWER = -0.8;
    static final double FLOWER_UP_TIMEOUT_SEC = 2.5;

    // ---------------- FIELD / TIMING ----------------

    private static final int PATH_TIMEOUT_MS = 3500;
    private static final int PARK_TIMEOUT_MS = 7000;

    private final ElapsedTime homeTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime shooterReadyTimer = new ElapsedTime();

    private double shooterTargetVelocity = 0;

    private boolean bangActive = false;
    private boolean shooterReadyTiming = false;

    // Flower homing state
    private boolean homingDone = false;     // homing finished (hit switch OR timed out)
    private boolean flowerHomed = false;    // flower actually reached the limit switch
    private boolean homingFailed = false;   // auto was blocked because flower never homed

    // ---------------- POSES ----------------

    private final PoseFactory p = PoseFactory.degrees();

    // First shot is taken from the start pose, so it needs no path.
    private final Pose startPose        = p.of(56, 8, 270);
    private final Pose intakeTilePose   = p.of(10, 15, 270);
    private final Pose intakeGardenPose = p.of(6, 8, 270);
    private final Pose secondShotPose   = p.of(22, 15, -132);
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
        // GateOpened=1;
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
                                   // GateOpened++;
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

    // ---------------- FLOWER HOMING (runs during INIT, same logic as TeleOp) ----------------

    private void updateFlowerHoming() {

        if (homingDone) {
            return;
        }

        if (limitSwitch.getState()) {
            // Reached the limit switch: flower is up.
            leftFlower.setPower(0);
            rightFlower.setPower(0);
            flowerHomed = true;
            homingDone = true;

        } else if (homeTimer.seconds() >= FLOWER_UP_TIMEOUT_SEC) {
            // Timed out without hitting the switch.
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
        return flowerHomed ? "DONE" : "FAILED";
    }

    // ---------------- AUTONOMOUS ROUTINE ----------------

    private Command autoRoutine() {
        return conditional(
                () -> flowerHomed,
                mainRoutine(),
                instant(() -> homingFailed = true)
        );
    }

    private Command mainRoutine() {
        return sequential(

                // ---- START FLYWHEEL + INTAKE (nothing runs in INIT except flower homing) ----

                instant(() -> {
                    setShooterVelocity(FIRST_SHOT_VELOCITY);
                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_IN);
                }),

                // ---- FIRST SHOT (1170, waits for the flywheel to spin up) ----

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

        // SHOOTER SETUP (configured only; the flywheel does NOT spin until START)

        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );

        // FLOWER DIRECTIONS (same as the TeleOp, where homing works)

        leftFlower.setDirection(CRServo.Direction.FORWARD);
        rightFlower.setDirection(CRServo.Direction.REVERSE);

        // SHOOTER GATE

        shooterGate.setDirection(Servo.Direction.FORWARD);
        shooterGate.setPosition(GATE_IN);

        // PEDRO INITIALIZATION

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // START FLOWER HOMING (runs in init_loop). Nothing else moves in INIT.

        homeTimer.reset();
    }

    // ---------------- INIT LOOP ----------------

    @Override
    public void init_loop() {

        follower.update();

        // INIT does only two things: home the flower and keep the gate closed.
        shooterGate.setPosition(GATE_IN);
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

        if (homingDone && !flowerHomed) {
            telemetry.addData("WARNING", "Check flower switch and direction");
        }

        telemetry.update();
    }

    // ---------------- START ----------------

    @Override
    public void start() {

        // If START was pressed while homing was still running, stop the servos
        // (init_loop no longer runs, so nothing else would stop them).
        leftFlower.setPower(0);
        rightFlower.setPower(0);

        // If homing hadn't finished yet, take one last reading of the switch.
        if (!homingDone) {
            flowerHomed = limitSwitch.getState();
            homingDone = true;
        }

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

        telemetry.addData("Shooter gate opened: ", GateOpened);
    }
}