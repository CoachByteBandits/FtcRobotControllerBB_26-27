package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "ALayout7Pedro", group = "Auto")
public class AutoLayout11Pedro extends OpMode {

    // Hardware
    private CRServo leftFlower;
    private CRServo rightFlower;
    private Servo shooterGate;
    private DcMotorEx shooter;
    private DcMotorEx intakeMotor;
    private DigitalChannel limitSwitch;
    private Follower follower;

    // Shooter
    private final double P = 1.75;
    private final double I = 0.005;
    private final double D = 0.025;
    private final double F = 13.5;
    static final double SHOOTER_VELOCITY = 1180;

    // Shooter Gate Positions
    static final double GATE_OUT = 0.185;
    static final double GATE_IN = 0.0;

    // Flower
    static final double FLOWER_UP_POWER = -0.8;
    static final double FLOWER_UP_TIMEOUT_SEC = 3.0;

    // Field/Timing
    static final double TILE_IN = 24;
    static final double START_X = 0;
    static final double START_Y = 0;
    private static final int PATH_TIMEOUT_MS = 3500;
    private static final int TURN_TIMEOUT_MS = 2000;
    private static final double HEADING_TOLERANCE_DEG = 4.0;
    private final ElapsedTime homeTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private double shooterTargetVelocity = 0;
    private boolean homingFailed = false;

    // Poses
    private final PoseFactory p = PoseFactory.degrees();

    private Pose rel(double tilesUp, double tilesLeft, double headingDeg) {
        return p.of(
                START_X + tilesUp * TILE_IN,
                START_Y - tilesLeft * TILE_IN,
                headingDeg);
    }

    private final Pose startPose       = p.of(START_X, START_Y, 0);
    private final Pose intakeStartPose = rel(-1.5, 2, 90);
    private final Pose intakeEndPose   = rel(0, 2.1, 0);
    private final Pose shootPose       = rel(-0.4, 1.7, 0);
    private final Pose shootPoseTurned = rel(-0.4, 1.7, -46);
    private final Pose parkPose        = rel(-4.5, 2, 0);

    // ---------------- PATHS ----------------

    private Path toIntakeStart() {
        return line(startPose, intakeStartPose).linear(startPose, intakeStartPose);
    }

    private Path intakeSweep() {
        return line(intakeStartPose, intakeEndPose).linear(intakeStartPose, intakeEndPose);
    }

    private Path toShootSpot() {
        return line(intakeEndPose, shootPose).linear(intakeEndPose, shootPose);
    }

    // Starts after the -46 degree turn, so it begins at shootPoseTurned.
    private Path toPark() {
        return line(shootPoseTurned, parkPose).linear(shootPoseTurned, parkPose);
    }

    // ---------------- COMMAND HELPERS ----------------

    // Drive a path, but give up waiting after PATH_TIMEOUT_MS (like your old GOTO timeout).
    private Command drive(Path path) {
        return sequential(
                instant(moveTimer::reset),
                follow(follower, path)
                        .until(() -> moveTimer.milliseconds() > PATH_TIMEOUT_MS)
        );
    }

    // Turn in place to the pose's heading (replaces turnToAngle).
    private Command turnTo(Pose target) {
        return sequential(
                instant(moveTimer::reset),
                hold(follower, target)
                        .until(() -> headingReached(target)
                                || moveTimer.milliseconds() > TURN_TIMEOUT_MS)
        );
    }

    private boolean headingReached(Pose target) {
        double err = AngleUnit.normalizeRadians(target.heading() - follower.pose().heading());
        return Math.abs(err) < Math.toRadians(HEADING_TOLERANCE_DEG);
    }

    // One gate open/close cycle.
    private Command shot(int outMs, int inMs) {
        return sequential(
                instant(() -> shooterGate.setPosition(GATE_OUT)),
                waitMs(outMs),
                instant(() -> shooterGate.setPosition(GATE_IN)),
                waitMs(inMs)
        );
    }

    // Flower homing: run up until the limit switch, or time out.
    private Command homeFlower() {
        return sequential(
                instant(homeTimer::reset),
                infinite(() -> {
                    leftFlower.setPower(FLOWER_UP_POWER);
                    rightFlower.setPower(FLOWER_UP_POWER);
                }).until(() -> limitSwitch.getState()
                        || homeTimer.seconds() > FLOWER_UP_TIMEOUT_SEC),
                instant(() -> {
                    leftFlower.setPower(0);
                    rightFlower.setPower(0);
                })
        );
    }

    // ---------------- THE ROUTINE ----------------

    private Command autoRoutine() {
        return sequential(
                homeFlower(),
                // Checked once, right after homing finishes.
                conditional(
                        () -> limitSwitch.getState(),
                        mainRoutine(),
                        instant(() -> homingFailed = true)   // safety stop, same as your old code
                )
        );
    }

    private Command mainRoutine() {
        return sequential(

                // ---- intake on, first shooting sequence ----
                instant(() -> intakeMotor.setVelocity(1400)),
                instant(() -> {
                    shooterGate.setPosition(GATE_IN);
                    setShooterVelocity(SHOOTER_VELOCITY);
                }),
                waitMs(4500),                                   // flywheel spin-up
                instant(() -> intakeMotor.setVelocity(2800)),

                shot(500, 1500), shot(500, 1500), shot(500, 1500), shot(500, 1500),

                instant(() -> shooterGate.setPosition(GATE_OUT)),
                waitMs(250),
                instant(() -> shooterGate.setPosition(GATE_IN)),

                // ---- movement sequence ----
                drive(toIntakeStart()),
                instant(() -> {
                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_IN);
                }),
                drive(intakeSweep()),
                instant(() -> shooterGate.setPosition(GATE_IN)),
                drive(toShootSpot()),
                instant(() -> shooterGate.setPosition(GATE_IN)),

                turnTo(shootPoseTurned),

                instant(() -> setShooterVelocity(1180)),
                waitMs(500),

                shot(500, 1000), shot(500, 1000), shot(500, 1000), shot(500, 1000),

                instant(() -> shooterGate.setPosition(GATE_OUT)),
                waitMs(500),

                drive(toPark()),

                // ---- stop intake ----
                instant(() -> {
                    intakeMotor.setVelocity(0);
                    intakeMotor.setPower(0.0);
                })
        );
    }

    // ---------------- OPMODE ----------------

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
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F));

        // FLOWER DIRECTIONS - SAME AS TELEOP
        leftFlower.setDirection(CRServo.Direction.REVERSE);
        rightFlower.setDirection(CRServo.Direction.FORWARD);

        // SHOOTER GATE
        shooterGate.setDirection(Servo.Direction.FORWARD);
        shooterGate.setPosition(GATE_IN);

        // PEDRO: keep the robot still during init (Pinpoint IMU calibrates).
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void init_loop() {
        follower.update();

        telemetry.addLine("Start Robot Parallel to Hive");
        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Flower Limit", limitSwitch.getState() ? "PRESSED" : "NOT PRESSED");
        addShooterTelemetry();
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

        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        if (homingFailed) {
            telemetry.addLine("Flower did not reach the limit switch. Autonomous stopped for safety.");
        }
        addShooterTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        intakeMotor.setPower(0);
        leftFlower.setPower(0);
        rightFlower.setPower(0);
        setShooterVelocity(0);
    }

    // ---------------- SHOOTER / TELEMETRY ----------------

    private void setShooterVelocity(double velocity) {
        shooterTargetVelocity = velocity;
        shooter.setVelocity(velocity);
    }

    private void addShooterTelemetry() {
        double actualVelocity = shooter.getVelocity();

        telemetry.addData("Shooter Target", "%.0f ticks/sec", shooterTargetVelocity);
        telemetry.addData("Shooter Actual", "%.0f ticks/sec", actualVelocity);
        telemetry.addData("Shooter Error", "%.0f ticks/sec",
                shooterTargetVelocity - actualVelocity);
    }
}