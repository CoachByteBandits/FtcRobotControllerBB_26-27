/*package org.firstinspires.ftc.teamcode;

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

@Autonomous(name = "AutoLayoutTwoTipBB", group = "Linear OPMODE")
public class AutoLayoutTwoTipBB extends OpMode {

    // ---------------- MECHANISM HARDWARE ----------------

    private CRServo leftFlower;
    private CRServo rightFlower;
    private Servo shooterGate;
    private DcMotorEx shooter;
    private DcMotorEx intakeMotor;
    private DigitalChannel limitSwitch;

    private Follower follower;

    // ---------------- SHOOTER PIDF ----------------

    private final double P = 1.17025;
    private final double I = 0.117025;
    private final double D = 0.0;
    private final double F = 11.7025;

    private static final double BANG_ENTER = 150.0;
    private static final double BANG_EXIT = 80.0;

    private static final double SHOOTER_READY_TOLERANCE = 25.0;
    private static final double SHOOTER_READY_STABLE_SEC = 0.2;
    private static final double SHOOTER_READY_TIMEOUT_SEC = 3.0;

    // Gate-open feed time for every shot.
    private static final int FEED_MS = 2800;

    static final double FIRST_SHOT_VELOCITY = 1140;
    static final double SECOND_SHOT_VELOCITY = 1160;
    static final double THIRD_SHOT_VELOCITY = 1180;   // TUNE
    static final double FOURTH_SHOT_VELOCITY = 1180;  // TUNE

    static final double INTAKE_VELOCITY = 2530;

    static final double GATE_OUT = 0.185;
    static final double GATE_IN = 0.0;

    // ---------------- FLOWER ----------------

    static final double FLOWER_UP_POWER = -0.8;
    static final double FLOWER_UP_TIMEOUT_SEC = 2.5;

    static final double FLOWER_DOWN_POWER = 0.8;
    static final double FLOWER_DOWN_SEC = 1.0;        // TUNE

    private enum FlowerState { IDLE, MOVING_UP, MOVING_DOWN }

    private FlowerState flowerState = FlowerState.IDLE;
    private boolean flowerHomed = false;
    private boolean homingFailed = false;

    // ---------------- TIMING ----------------

    // Skip the fourth shot cycle if this much time has already passed.
    private static final double LAST_CYCLE_CUTOFF_SEC = 29.0;
    private final ElapsedTime autoTimer = new ElapsedTime();

    private static final int PATH_TIMEOUT_MS = 3500;
    private static final int LONG_PATH_TIMEOUT_MS = 5000;
    private static final int PARK_TIMEOUT_MS = 7000;

    // Flower intake poses: max time allowed to reach the pose, then wait this long there.
    private static final int FLOWER_INTAKE_TIMEOUT_MS = 1500;   // TUNE
    private static final int INTAKE_DWELL_MS = 1100;            // TUNE (about 1-1.2 sec)

    private static final int GARDEN_DWELL_MS = 600;   // TUNE

    private final ElapsedTime flowerTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime shooterReadyTimer = new ElapsedTime();

    private double shooterTargetVelocity = 0;
    private boolean bangActive = false;
    private boolean shooterReadyTiming = false;

    private int gateOpened = 0;
    private String shootingStatus = "NOT STARTED";

    // ---------------- POSES ----------------

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose           = p.of(56, 8, 270);       // first shot is here
    private final Pose intakePose          = p.of(5, 15, 270);
    private final Pose intakeGardenPose    = p.of(5, 8, 270);
    private final Pose secondShotPose      = p.of(22, 15, -130);
    private final Pose flower1ApproachPose = p.of(14, 50, 180);
    private final Pose flower1IntakePose   = p.of(9, 50, 180);
    private final Pose thirdShotPose       = p.of(24, 128, 124);
    private final Pose flower2ApproachPose = p.of(48, 125, 90);   // heading 90 assumed
    private final Pose flower2Pose         = p.of(48, 132, 90);
    private final Pose fourthShotPose      = p.of(24, 128, 124);
    private final Pose parkPose            = p.of(9, 121, 180);

    // ---------------- PATHS ----------------

    private Path path(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    private Path toPark() {
        return line(fourthShotPose, parkPose).reverseTangent();
    }

    // ---------------- COMMAND HELPERS ----------------

    private Command drive(Path path, int timeoutMs) {
        return sequential(
                instant(moveTimer::reset),
                follow(follower, path)
                        .until(() -> moveTimer.milliseconds() > timeoutMs)
        );
    }

    private Command drive(Path path) {
        return drive(path, PATH_TIMEOUT_MS);
    }

    // Waits for a flower move that is already running.
    private Command waitForFlower() {
        return infinite(() -> { }).until(() -> flowerState == FlowerState.IDLE);
    }

    private boolean timeForLastCycle() {
        return autoTimer.seconds() < LAST_CYCLE_CUTOFF_SEC;
    }

    // Starts raising the flower and lets the robot keep going.
    private Command flowerUp() {
        return instant(this::startFlowerUp);
    }

    private Command spinUp(double velocity) {
        return instant(() -> setShooterVelocity(velocity));
    }

    // ---------------- SHOOTING SEQUENCE ----------------

    private Command shootAllWhenReady() {

        return sequential(

                instant(() -> {
                    moveTimer.reset();
                    shootingStatus = "WAITING FOR SHOOTER";
                }),

                infinite(() -> { }).until(() ->
                        shooterAtTargetStable()
                                || moveTimer.seconds() >= SHOOTER_READY_TIMEOUT_SEC),

                // Always open the gate. If the shooter never settled inside the
                // tolerance before the timeout, fire anyway instead of skipping the shot.
                sequential(
                        instant(() -> {
                            shootingStatus = shooterAtTargetStable()
                                    ? "GATE OPEN"
                                    : "GATE OPEN - SHOOTER NOT STABLE";
                            gateOpened++;
                            intakeMotor.setVelocity(INTAKE_VELOCITY);
                            shooterGate.setPosition(GATE_OUT);
                        }),

                        waitMs(FEED_MS),

                        instant(() -> {
                            shooterGate.setPosition(GATE_IN);
                            shootingStatus = "SHOT COMPLETE";
                        })
                )
        );
    }

    // ---------------- SHOOTER CONTROLLER ----------------

    private void setShooterVelocity(double velocity) {

        shooterTargetVelocity = velocity;
        bangActive = false;
        shooterReadyTiming = false;
        shooterReadyTimer.reset();

        if (velocity <= 0) {
            shooter.setVelocity(0);
        }
    }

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

        if (Math.abs(velocityNow - shooterTargetVelocity) <= SHOOTER_READY_TOLERANCE) {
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

    // ---------------- FLOWER CONTROL ----------------

    // If telemetry says PRESSED while nothing touches the switch, use !limitSwitch.getState()
    private boolean flowerSwitchPressed() {
        return limitSwitch.getState();
    }

    private void setFlowerPower(double power) {
        leftFlower.setPower(power);
        rightFlower.setPower(power);
    }

    private void startFlowerUp() {
        flowerState = FlowerState.MOVING_UP;
        flowerTimer.reset();
    }

    private void startFlowerDown() {
        flowerState = FlowerState.MOVING_DOWN;
        flowerTimer.reset();
        setFlowerPower(FLOWER_DOWN_POWER);
    }

    private void updateFlower() {

        if (flowerState == FlowerState.MOVING_UP) {

            if (flowerSwitchPressed()) {
                setFlowerPower(0);
                flowerHomed = true;
                flowerState = FlowerState.IDLE;
            } else if (flowerTimer.seconds() >= FLOWER_UP_TIMEOUT_SEC) {
                setFlowerPower(0);
                flowerState = FlowerState.IDLE;
            } else {
                setFlowerPower(FLOWER_UP_POWER);
            }

        } else if (flowerState == FlowerState.MOVING_DOWN) {

            if (flowerTimer.seconds() >= FLOWER_DOWN_SEC) {
                setFlowerPower(0);
                flowerState = FlowerState.IDLE;
            } else {
                setFlowerPower(FLOWER_DOWN_POWER);
            }
        }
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

                // ---- FIRST SHOT (from the start pose, no driving) ----
                instant(() -> {
                    setShooterVelocity(FIRST_SHOT_VELOCITY);
                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                    shooterGate.setPosition(GATE_IN);
                }),
                shootAllWhenReady(),

                // ---- INTAKE ----
                drive(path(startPose, intakePose)),
                drive(path(intakePose, intakeGardenPose), FLOWER_INTAKE_TIMEOUT_MS),
                waitMs(GARDEN_DWELL_MS),   // wait 0.6 sec at the garden

                // ---- SECOND SHOT ----
                spinUp(SECOND_SHOT_VELOCITY),
                drive(path(intakeGardenPose, secondShotPose)),   // CHANGED: was intakePose
                instant(this::startFlowerDown),   // lowers during the shot
                shootAllWhenReady(),

                // ---- FLOWER INTAKE 1 ----
                waitForFlower(),
                drive(path(secondShotPose, flower1ApproachPose)),   // to (12, 72) at 180
                drive(path(flower1ApproachPose, flower1IntakePose), FLOWER_INTAKE_TIMEOUT_MS), // then to (9, 72) at 180
                waitMs(INTAKE_DWELL_MS),                                                       // intake wait

                // ---- THIRD SHOT ----
                flowerUp(),
                spinUp(THIRD_SHOT_VELOCITY),
                drive(path(flower1IntakePose, thirdShotPose), LONG_PATH_TIMEOUT_MS),
                // Lower the flower during the third shot only if there is time for cycle 4
                conditional(
                        this::timeForLastCycle,
                        instant(this::startFlowerDown),
                        instant(() -> { })
                ),
                shootAllWhenReady(),

                // ---- FLOWER INTAKE 2 + FOURTH SHOT ----
                conditional(
                        this::timeForLastCycle,
                        sequential(
                                waitForFlower(),
                                drive(path(thirdShotPose, flower2ApproachPose)),                          // to (50, 125)
                                drive(path(flower2ApproachPose, flower2Pose), FLOWER_INTAKE_TIMEOUT_MS),   // then flower 2
                                waitMs(INTAKE_DWELL_MS),                                                   // intake wait
                                flowerUp(),
                                spinUp(FOURTH_SHOT_VELOCITY),
                                drive(path(flower2Pose, fourthShotPose)),
                                shootAllWhenReady()
                        ),
                        flowerUp()
                ),

                // ---- PARK ----
                drive(toPark(), PARK_TIMEOUT_MS),

                instant(() -> {
                    intakeMotor.setVelocity(0);
                    setShooterVelocity(0);
                })
        );
    }

    // ---------------- INIT ----------------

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

        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );

        leftFlower.setDirection(CRServo.Direction.FORWARD);
        rightFlower.setDirection(CRServo.Direction.REVERSE);

        shooterGate.setDirection(Servo.Direction.FORWARD);
        shooterGate.setPosition(GATE_IN);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // Home the flower during INIT
        startFlowerUp();
    }

    @Override
    public void init_loop() {

        follower.update();
        updateFlower();

        telemetry.addLine("Start Robot Parallel to Hive");
        telemetry.addData("Flower Limit", flowerSwitchPressed() ? "PRESSED" : "NOT PRESSED");
        telemetry.addData("Homing",
                flowerState != FlowerState.IDLE ? "RUNNING" : flowerHomed ? "DONE" : "FAILED");
        addPoseTelemetry();
        telemetry.update();
    }

    // ---------------- START / LOOP / STOP ----------------

    @Override
    public void start() {

        setFlowerPower(0);
        flowerState = FlowerState.IDLE;

        if (flowerSwitchPressed()) {
            flowerHomed = true;
        }

        autoTimer.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {

        follower.update();
        updateFlower();
        Scheduler.execute();
        updateShooterController();

        addPoseTelemetry();
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Flower", flowerState);
        telemetry.addData("Shooter Target", "%.0f ticks/sec", shooterTargetVelocity);
        telemetry.addData("Shooter Actual", "%.0f ticks/sec", Math.abs(shooter.getVelocity()));
        telemetry.addData("Shooter Control", bangActive ? "BANG - FULL POWER" : "PIDF HOLD");
        telemetry.addData("SHOOTING STATUS", shootingStatus);
        telemetry.addData("GATE OPEN COUNT", gateOpened);

        if (homingFailed) {
            telemetry.addLine("Flower did not reach the limit switch. Autonomous stopped for safety.");
        }

        telemetry.update();
    }

    private void addPoseTelemetry() {
        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
    }

    @Override
    public void stop() {

        intakeMotor.setPower(0);
        setFlowerPower(0);
        shooterGate.setPosition(GATE_IN);
        setShooterVelocity(0);
    }
}*/
package org.firstinspires.ftc.teamcode.comp;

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

@Autonomous(name = "AutoLayoutTwoTipBB", group = "Comp Auto")
public class AutoLayoutTwoTipBB extends OpMode {

    // ---------------- MECHANISM HARDWARE ----------------

    private CRServo leftFlower;
    private CRServo rightFlower;
    private Servo shooterGate;
    private DcMotorEx shooter;
    private DcMotorEx intakeMotor;
    private DigitalChannel limitSwitch;

    private Follower follower;

    // ---------------- SHOOTER PIDF ----------------

    private final double P = 1.17025;
    private final double I = 0.117025;
    private final double D = 0.0;
    private final double F = 11.7025;

    private static final double BANG_ENTER = 150.0;
    private static final double BANG_EXIT = 80.0;

    private static final double SHOOTER_READY_TOLERANCE = 25.0;
    private static final double SHOOTER_READY_STABLE_SEC = 0.2;
    private static final double SHOOTER_READY_TIMEOUT_SEC = 3.0;

    // Gate-open feed time for every shot.
    private static final int FEED_MS = 2800;

    static final double FIRST_SHOT_VELOCITY = 1140;
    static final double SECOND_SHOT_VELOCITY = 1160;
    static final double THIRD_SHOT_VELOCITY = 1180;   // TUNE
    static final double FOURTH_SHOT_VELOCITY = 1180;  // TUNE

    static final double INTAKE_VELOCITY = 2530;

    static final double GATE_OUT = 0.185;
    static final double GATE_IN = 0.0;

    // ---------------- FLOWER ----------------

    static final double FLOWER_UP_POWER = -0.8;
    static final double FLOWER_UP_TIMEOUT_SEC = 2.5;

    static final double FLOWER_DOWN_POWER = 0.8;
    static final double FLOWER_DOWN_SEC = 1.0;        // TUNE

    private enum FlowerState { IDLE, MOVING_UP, MOVING_DOWN }

    private FlowerState flowerState = FlowerState.IDLE;
    private boolean flowerHomed = false;
    private boolean homingFailed = false;

    // ---------------- TIMING ----------------

    // Skip the fourth shot cycle if this much time has already passed.
    private static final double LAST_CYCLE_CUTOFF_SEC = 29.0;
    private final ElapsedTime autoTimer = new ElapsedTime();

    private static final int PATH_TIMEOUT_MS = 3500;
    private static final int LONG_PATH_TIMEOUT_MS = 5000;
    private static final int PARK_TIMEOUT_MS = 7000;

    // Flower intake poses: max time allowed to reach the pose, then wait this long there.
    private static final int FLOWER_INTAKE_TIMEOUT_MS = 1500;   // TUNE
    private static final int INTAKE_DWELL_MS = 1100;            // TUNE (about 1-1.2 sec)

    private static final int GARDEN_DWELL_MS = 600;   // TUNE

    private final ElapsedTime flowerTimer = new ElapsedTime();
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime shooterReadyTimer = new ElapsedTime();

    private double shooterTargetVelocity = 0;
    private boolean bangActive = false;
    private boolean shooterReadyTiming = false;

    private int gateOpened = 0;
    private String shootingStatus = "NOT STARTED";

    // ---------------- POSES ----------------

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose       = p.of(56, 8, 270);       // first shot is here
    private final Pose intakePose      = p.of(5, 15, 270);
    private final Pose intakeGardenPose = p.of(5, 8, 270);
    private final Pose secondShotPose  = p.of(22, 15, -130);
    private final Pose flower1ApproachPose = p.of(14, 50, 180);
    private final Pose flower1IntakePose   = p.of(9, 50, 180);
    private final Pose thirdShotPose   = p.of(24, 128, 124);
    private final Pose flower2ApproachPose = p.of(48, 125, 90);   // heading 90 assumed
    private final Pose flower2Pose     = p.of(48, 132, 90);
    private final Pose fourthShotPose  = p.of(24, 128, 124);
    private final Pose parkPose        = p.of(9, 121, 0);

    // ---------------- PATHS ----------------

    private Path path(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    private Path toPark() {
        return line(fourthShotPose, parkPose).reverseTangent();
    }

    // ---------------- COMMAND HELPERS ----------------

    private Command drive(Path path, int timeoutMs) {
        return sequential(
                instant(moveTimer::reset),
                follow(follower, path)
                        .until(() -> moveTimer.milliseconds() > timeoutMs)
        );
    }

    private Command drive(Path path) {
        return drive(path, PATH_TIMEOUT_MS);
    }

    // Waits for a flower move that is already running.
    private Command waitForFlower() {
        return infinite(() -> { }).until(() -> flowerState == FlowerState.IDLE);
    }

    private boolean timeForLastCycle() {
        return autoTimer.seconds() < LAST_CYCLE_CUTOFF_SEC;
    }

    // Starts raising the flower and lets the robot keep going.
    private Command flowerUp() {
        return instant(this::startFlowerUp);
    }

    private Command spinUp(double velocity) {
        return instant(() -> setShooterVelocity(velocity));
    }

    // ---------------- SHOOTING SEQUENCE ----------------

    private Command shootAllWhenReady() {

        return sequential(

                instant(() -> {
                    moveTimer.reset();
                    shootingStatus = "WAITING FOR SHOOTER";
                }),

                infinite(() -> { }).until(() ->
                        shooterAtTargetStable()
                                || moveTimer.seconds() >= SHOOTER_READY_TIMEOUT_SEC),

                // Always open the gate. If the shooter never settled inside the
                // tolerance before the timeout, fire anyway instead of skipping the shot.
                sequential(
                        instant(() -> {
                            shootingStatus = shooterAtTargetStable()
                                    ? "GATE OPEN"
                                    : "GATE OPEN - SHOOTER NOT STABLE";
                            gateOpened++;
                            intakeMotor.setVelocity(INTAKE_VELOCITY);
                            shooterGate.setPosition(GATE_OUT);
                        }),

                        waitMs(FEED_MS),

                        instant(() -> {
                            shooterGate.setPosition(GATE_IN);
                            shootingStatus = "SHOT COMPLETE";
                        })
                )
        );
    }

    // ---------------- SHOOTER CONTROLLER ----------------

    private void setShooterVelocity(double velocity) {

        shooterTargetVelocity = velocity;
        bangActive = false;
        shooterReadyTiming = false;
        shooterReadyTimer.reset();

        if (velocity <= 0) {
            shooter.setVelocity(0);
        }
    }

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

        if (Math.abs(velocityNow - shooterTargetVelocity) <= SHOOTER_READY_TOLERANCE) {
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

    // ---------------- FLOWER CONTROL ----------------

    // If telemetry says PRESSED while nothing touches the switch, use !limitSwitch.getState()
    private boolean flowerSwitchPressed() {
        return limitSwitch.getState();
    }

    private void setFlowerPower(double power) {
        leftFlower.setPower(power);
        rightFlower.setPower(power);
    }

    private void startFlowerUp() {
        flowerState = FlowerState.MOVING_UP;
        flowerTimer.reset();
    }

    private void startFlowerDown() {
        flowerState = FlowerState.MOVING_DOWN;
        flowerTimer.reset();
        setFlowerPower(FLOWER_DOWN_POWER);
    }

    private void updateFlower() {

        if (flowerState == FlowerState.MOVING_UP) {

            if (flowerSwitchPressed()) {
                setFlowerPower(0);
                flowerHomed = true;
                flowerState = FlowerState.IDLE;
            } else if (flowerTimer.seconds() >= FLOWER_UP_TIMEOUT_SEC) {
                setFlowerPower(0);
                flowerState = FlowerState.IDLE;
            } else {
                setFlowerPower(FLOWER_UP_POWER);
            }

        } else if (flowerState == FlowerState.MOVING_DOWN) {

            if (flowerTimer.seconds() >= FLOWER_DOWN_SEC) {
                setFlowerPower(0);
                flowerState = FlowerState.IDLE;
            } else {
                setFlowerPower(FLOWER_DOWN_POWER);
            }
        }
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

                // ---- FIRST SHOT (from the start pose, no driving) ----
                instant(() -> {
                    setShooterVelocity(FIRST_SHOT_VELOCITY);
                    intakeMotor.setVelocity(INTAKE_VELOCITY);
                    shooterGate.setPosition(GATE_IN);
                }),
                shootAllWhenReady(),

                // ---- INTAKE ----
                drive(path(startPose, intakePose)),
                drive(path(intakePose, intakeGardenPose), FLOWER_INTAKE_TIMEOUT_MS),
                waitMs(GARDEN_DWELL_MS),   // wait 0.6 sec at the garden

                // ---- SECOND SHOT ----
                spinUp(SECOND_SHOT_VELOCITY),
                drive(path(intakeGardenPose, secondShotPose)),   // CHANGED: was intakePose
                instant(this::startFlowerDown),   // lowers during the shot
                shootAllWhenReady(),

                // ---- FLOWER INTAKE 1 ----
                waitForFlower(),
                drive(path(secondShotPose, flower1ApproachPose)),   // to (14, 50) at 180
                drive(path(flower1ApproachPose, flower1IntakePose), FLOWER_INTAKE_TIMEOUT_MS), // then to (9, 50) at 180
                waitMs(INTAKE_DWELL_MS),                                                       // intake wait
                drive(path(flower1IntakePose, flower1ApproachPose), FLOWER_INTAKE_TIMEOUT_MS), // NEW: back out to approach pose

                // ---- THIRD SHOT ----
                flowerUp(),
                spinUp(THIRD_SHOT_VELOCITY),
                drive(path(flower1ApproachPose, thirdShotPose), LONG_PATH_TIMEOUT_MS),   // CHANGED: was from flower1IntakePose
                // Lower the flower during the third shot only if there is time for cycle 4
                conditional(
                        this::timeForLastCycle,
                        instant(this::startFlowerDown),
                        instant(() -> { })
                ),
                shootAllWhenReady(),

                // ---- FLOWER INTAKE 2 + FOURTH SHOT ----
                conditional(
                        this::timeForLastCycle,
                        sequential(
                                waitForFlower(),
                                drive(path(thirdShotPose, flower2ApproachPose)),                          // to (48, 125)
                                drive(path(flower2ApproachPose, flower2Pose), FLOWER_INTAKE_TIMEOUT_MS),   // then flower 2
                                waitMs(INTAKE_DWELL_MS),                                                   // intake wait
                                flowerUp(),
                                spinUp(FOURTH_SHOT_VELOCITY),
                                drive(path(flower2Pose, fourthShotPose)),
                                shootAllWhenReady()
                        ),
                        flowerUp()
                ),

                // ---- PARK ----
                drive(toPark(), PARK_TIMEOUT_MS),

                instant(() -> {
                    intakeMotor.setVelocity(0);
                    setShooterVelocity(0);
                })
        );
    }

    // ---------------- INIT ----------------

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

        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );

        leftFlower.setDirection(CRServo.Direction.FORWARD);
        rightFlower.setDirection(CRServo.Direction.REVERSE);

        shooterGate.setDirection(Servo.Direction.FORWARD);
        shooterGate.setPosition(GATE_IN);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // Home the flower during INIT
        startFlowerUp();
    }

    @Override
    public void init_loop() {

        follower.update();
        updateFlower();

        telemetry.addLine("Start Robot Parallel to Hive");
        telemetry.addData("Flower Limit", flowerSwitchPressed() ? "PRESSED" : "NOT PRESSED");
        telemetry.addData("Homing",
                flowerState != FlowerState.IDLE ? "RUNNING" : flowerHomed ? "DONE" : "FAILED");
        addPoseTelemetry();
        telemetry.update();
    }

    // ---------------- START / LOOP / STOP ----------------

    @Override
    public void start() {

        setFlowerPower(0);
        flowerState = FlowerState.IDLE;

        if (flowerSwitchPressed()) {
            flowerHomed = true;
        }

        autoTimer.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {

        follower.update();
        updateFlower();
        Scheduler.execute();
        updateShooterController();

        addPoseTelemetry();
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Flower", flowerState);
        telemetry.addData("Shooter Target", "%.0f ticks/sec", shooterTargetVelocity);
        telemetry.addData("Shooter Actual", "%.0f ticks/sec", Math.abs(shooter.getVelocity()));
        telemetry.addData("Shooter Control", bangActive ? "BANG - FULL POWER" : "PIDF HOLD");
        telemetry.addData("SHOOTING STATUS", shootingStatus);
        telemetry.addData("GATE OPEN COUNT", gateOpened);

        if (homingFailed) {
            telemetry.addLine("Flower did not reach the limit switch. Autonomous stopped for safety.");
        }

        telemetry.update();
    }

    private void addPoseTelemetry() {
        telemetry.addData("X", "%.2f", follower.pose().x());
        telemetry.addData("Y", "%.2f", follower.pose().y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
    }

    @Override
    public void stop() {

        intakeMotor.setPower(0);
        setFlowerPower(0);
        shooterGate.setPosition(GATE_IN);
        setShooterVelocity(0);
    }
}