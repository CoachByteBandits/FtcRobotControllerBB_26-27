package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_P;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_I;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_D;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.SHOOTER_F;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Shooter PIDF Tuning V2")
public class ShooterPIDFTest2 extends LinearOpMode {

    private DcMotorEx shooter;
    private DcMotorEx flywheelBooster;
    private DcMotorEx intakeMotor;
    private Servo shooterGate;

    // goBILDA Pinpoint
    private GoBildaPinpointDriver pinpoint;

    private double targetVelocity = 1160;

    // Starting PIDF values
    private double P = SHOOTER_P;
    private double I = SHOOTER_I;
    private double D = SHOOTER_D;
    private double F = SHOOTER_F;

    // Hybrid PIDF + Bang-Bang hysteresis settings
    // Activate boost below target - BANG_ENTER.
    // Deactivate boost at or above target - BANG_EXIT.
    // PIDF remains active; bang-bang temporarily raises the velocity setpoint.
    public static final double BANG_ENTER = 100.0; // ticks/sec below target
    public static final double BANG_EXIT = 60.0;   // ticks/sec below target
    public static final double BANG_BANG_BOOST = 100.0; // extra commanded ticks/sec
    private boolean shooterBangBangActive = false;
    private boolean boosterBangBangActive = false;

    private boolean fineMode = false;

    // Shooter gate positions
    static final double GATE_OUT = 0.35;
    static final double GATE_IN = 0.0;

    // Pinpoint offsets
    static final double PINPOINT_OFFSET_X = -82;
    static final double PINPOINT_OFFSET_Y = -123;

    // Button press detection
    private boolean prevA, prevB;
    private boolean prevUp, prevDown;
    private boolean prevLeft, prevRight;
    private boolean prevX, prevY;
    private boolean prevLB, prevRB;
    private boolean prevStick;

    // Sequence timer
    private ElapsedTime sequenceTimer = new ElapsedTime();
    private int sequencePhase = 0;

    // Velocity graph settings
    private static final int GRAPH_WIDTH = 40;
    private static final int GRAPH_HEIGHT = 9;
    private static final double GRAPH_MAX = 2000.0;

    private double[] targetHistory = new double[GRAPH_WIDTH];
    private double[] actualHistory = new double[GRAPH_WIDTH];

    private int graphIndex = 0;
    private int graphCount = 0;

    private ElapsedTime graphTimer = new ElapsedTime();

    @Override
    public void runOpMode() {

        shooter = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheelBooster = hardwareMap.get(DcMotorEx.class, "flywheelBooster");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        shooterGate = hardwareMap.get(Servo.class, "shooterGate");

        // Initialize Pinpoint
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Shooter and intake configuration
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelBooster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelBooster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setDirection(DcMotor.Direction.FORWARD);
        flywheelBooster.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);

        shooterGate.setPosition(GATE_IN);

        // Configure Pinpoint
        pinpoint.setOffsets(PINPOINT_OFFSET_X, PINPOINT_OFFSET_Y, DistanceUnit.MM);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        // Apply starting PIDF values
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );
        flywheelBooster.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );

        telemetry.addLine("Shooter PIDF Tuning");
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("P", P);
        telemetry.addData("I", I);
        telemetry.addData("D", D);
        telemetry.addData("F", F);
        telemetry.addLine("Fine Mode: Hold left stick button to toggle");
        telemetry.addLine("Pinpoint Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // Reset Pinpoint position and heading

        sleep(500);

        // Start timers
        sequenceTimer.reset();
        graphTimer.reset();

        while (opModeIsActive()) {

            // Shooter PIDF Tuning Controls
            double velocityStep = fineMode ? 1 : 10;
            double pStep = fineMode ? 0.01 : 0.1;
            double iStep = fineMode ? 0.0001 : 0.001;
            double dStep = fineMode ? 0.0001 : 0.001;
            double fStep = fineMode ? 0.01 : 0.1;

            // Target velocity
            if (gamepad1.a && !prevA) {
                targetVelocity += velocityStep;
            }

            if (gamepad1.b && !prevB) {
                targetVelocity -= velocityStep;
            }

            // P adjustment
            if (gamepad1.dpad_up && !prevUp) {
                P += pStep;
            }

            if (gamepad1.dpad_down && !prevDown) {
                P -= pStep;
            }

            // F adjustment
            if (gamepad1.dpad_right && !prevRight) {
                F += fStep;
            }

            if (gamepad1.dpad_left && !prevLeft) {
                F -= fStep;
            }

            // I adjustment
            if (gamepad1.x && !prevX) {
                I += iStep;
            }

            if (gamepad1.y && !prevY) {
                I -= iStep;
            }

            // D adjustment
            if (gamepad1.right_bumper && !prevRB) {
                D += dStep;
            }

            if (gamepad1.left_bumper && !prevLB) {
                D -= dStep;
            }

            // Toggle fine mode
            if (gamepad1.left_stick_button && !prevStick) {
                fineMode = !fineMode;
            }

            // Update button states
            prevA = gamepad1.a;
            prevB = gamepad1.b;

            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevLeft = gamepad1.dpad_left;
            prevRight = gamepad1.dpad_right;

            prevX = gamepad1.x;
            prevY = gamepad1.y;

            prevLB = gamepad1.left_bumper;
            prevRB = gamepad1.right_bumper;

            prevStick = gamepad1.left_stick_button;

            // Apply adjustable PIDF coefficients to both motors.
            shooter.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(P, I, D, F)
            );
            flywheelBooster.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(P, I, D, F)
            );

            // Read each motor's current velocity before calculating its command.
            double shooterActualVelocity = shooter.getVelocity();
            double boosterActualVelocity = flywheelBooster.getVelocity();

            // Independent bang-bang hysteresis for each motor.
            // Example at target 1160:
            // ON below 1060 (target - 100).
            // Once ON, remain ON until velocity reaches 1100 (target - 60).
            // Between 1060 and 1100, the previous state is retained.
            if (!shooterBangBangActive
                    && shooterActualVelocity < targetVelocity - BANG_ENTER) {
                shooterBangBangActive = true;
            } else if (shooterBangBangActive
                    && shooterActualVelocity >= targetVelocity - BANG_EXIT) {
                shooterBangBangActive = false;
            }

            if (!boosterBangBangActive
                    && boosterActualVelocity < targetVelocity - BANG_ENTER) {
                boosterBangBangActive = true;
            } else if (boosterBangBangActive
                    && boosterActualVelocity >= targetVelocity - BANG_EXIT) {
                boosterBangBangActive = false;
            }

            // PIDF controls each motor's velocity. Bang-bang adds a temporary
            // setpoint boost only while that motor is significantly below target.
            double shooterCommandVelocity = targetVelocity
                    + (shooterBangBangActive ? BANG_BANG_BOOST : 0.0);
            double boosterCommandVelocity = targetVelocity
                    + (boosterBangBangActive ? BANG_BANG_BOOST : 0.0);

            shooter.setVelocity(shooterCommandVelocity);
            flywheelBooster.setVelocity(boosterCommandVelocity);

            // Update Pinpoint and read heading
            pinpoint.update();

            Pose2D position = pinpoint.getPosition();

            double headingDegrees = position.getHeading(
                    AngleUnit.DEGREES
            );

            // Intake and Gate Sequence
            switch (sequencePhase) {

                // PHASE 0: First 7 seconds
                case 0:

                    intakeMotor.setVelocity(1120);
                    shooterGate.setPosition(GATE_IN);

                    if (sequenceTimer.seconds() >= 7.0) {
                        sequencePhase = 1;
                        sequenceTimer.reset();
                    }

                    break;

                // PHASE 1: Next 1 second
                case 1:

                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_IN);

                    if (sequenceTimer.seconds() >= 1.0) {
                        sequencePhase = 2;
                    }

                    break;

                // PHASE 2: Intake full speed, gate open
                case 2:
                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_OUT);

                    break;
            }

            // Calculate errors using the actual measured velocities.
            double shooterError = targetVelocity - shooterActualVelocity;
            double boosterError = targetVelocity - boosterActualVelocity;
            double shooterErrorPercent = 0;
            double boosterErrorPercent = 0;

            if (targetVelocity != 0) {
                shooterErrorPercent = (shooterError / targetVelocity) * 100.0;
                boosterErrorPercent = (boosterError / targetVelocity) * 100.0;
            }

            // Update Velocity Graph
            if (graphTimer.seconds() >= 0.2) {

                targetHistory[graphIndex] = targetVelocity;
                actualHistory[graphIndex] = shooterActualVelocity;

                graphIndex = (graphIndex + 1) % GRAPH_WIDTH;

                if (graphCount < GRAPH_WIDTH) {
                    graphCount++;
                }

                graphTimer.reset();
            }

            // Telemetry
            telemetry.addLine("Shooter Velocity");
            telemetry.addData("Target Velocity", "%.1f", targetVelocity);
            telemetry.addData("Actual Velocity", "%.1f", shooterActualVelocity);
            telemetry.addData("shooter Velocity Error", "%.1f", shooterError);
            telemetry.addData("Booster Velocity Error", "%.1f", boosterError);

            telemetry.addData("shooter Error Percent", "%.2f%%", shooterErrorPercent);
            telemetry.addData("Booster Error Percent", "%.2f%%", boosterErrorPercent);
            telemetry.addData("Bang Enter / Exit", "%.0f / %.0f", BANG_ENTER, BANG_EXIT);
            telemetry.addData("Bang Boost", "%.0f ticks/sec", BANG_BANG_BOOST);
            telemetry.addData("Shooter Bang-Bang", shooterBangBangActive ? "BOOSTING" : "OFF");
            telemetry.addData("Booster Bang-Bang", boosterBangBangActive ? "BOOSTING" : "OFF");
            telemetry.addData("Shooter Command", "%.1f", shooterCommandVelocity);
            telemetry.addData("Booster Command", "%.1f", boosterCommandVelocity);

            // Pinpoint Heading Telemetry
            telemetry.addLine();
            telemetry.addLine("PINPOINT");
            telemetry.addData("Robot Heading", "%.1f degrees", headingDegrees);

            telemetry.addLine();
            telemetry.addLine("Shooter PIDF Values");
            telemetry.addData("P", "%.4f", P);
            telemetry.addData("I", "%.4f", I);
            telemetry.addData("D", "%.4f", D);
            telemetry.addData("F", "%.4f", F);
            telemetry.addData("Fine Mode", fineMode);

            telemetry.addLine();
            telemetry.addLine("Booster PIDF Values");
            telemetry.addData("P", "%.4f", P);
            telemetry.addData("I", "%.4f", I);
            telemetry.addData("D", "%.4f", D);
            telemetry.addData("F", "%.4f", F);
            telemetry.addData("Fine Mode", fineMode);

            telemetry.addLine();
            telemetry.addLine("Intake Sequence");
            telemetry.addData("Sequence Phase", sequencePhase);
            telemetry.addData("Sequence Time", "%.1f sec", sequenceTimer.seconds());
            telemetry.addData("Intake Command", sequencePhase == 0 ? 1120 : 2800);
            telemetry.addData("Gate", sequencePhase == 2 ? "OPEN" : "CLOSED");

            telemetry.addLine();
            telemetry.addLine("Velocity Graph");
            telemetry.addLine("T = Target | A = Actual | * = Both");
            telemetry.addLine(createGraph());

            telemetry.update();

            sleep(50);
        }

        // Stop Motors When OpMode Ends
        shooter.setVelocity(0);
        shooter.setPower(0);
        flywheelBooster.setVelocity(0);
        flywheelBooster.setPower(0);

        intakeMotor.setVelocity(0);
        intakeMotor.setPower(0);
        shooterGate.setPosition(GATE_IN);
    }

    // Create wait function
    private void waitWithTelemetry(long durationMs) {

        long endTime = System.currentTimeMillis() + durationMs;

        while (opModeIsActive()
                && !isStopRequested()
                && System.currentTimeMillis() < endTime) {

            idle();
        }
    }

    // ASCII Velocity Graph
    private String createGraph() {

        char[][] graph = new char[GRAPH_HEIGHT][GRAPH_WIDTH];

        for (int row = 0; row < GRAPH_HEIGHT; row++) {
            for (int col = 0; col < GRAPH_WIDTH; col++) {
                graph[row][col] = ' ';
            }
        }

        for (int i = 0; i < graphCount; i++) {

            int historyIndex =
                    (graphIndex - graphCount + i + GRAPH_WIDTH)
                            % GRAPH_WIDTH;

            double target = targetHistory[historyIndex];
            double actual = actualHistory[historyIndex];

            int targetRow = (int) Math.round(
                    (target / GRAPH_MAX) * (GRAPH_HEIGHT - 1)
            );

            int actualRow = (int) Math.round(
                    (actual / GRAPH_MAX) * (GRAPH_HEIGHT - 1)
            );

            targetRow = Math.max(0, Math.min(GRAPH_HEIGHT - 1, targetRow));
            actualRow = Math.max(0, Math.min(GRAPH_HEIGHT - 1, actualRow));

            targetRow = GRAPH_HEIGHT - 1 - targetRow;
            actualRow = GRAPH_HEIGHT - 1 - actualRow;

            graph[targetRow][i] = 'T';

            if (graph[actualRow][i] == 'T') {
                graph[actualRow][i] = '*';
            } else {
                graph[actualRow][i] = 'A';
            }
        }

        StringBuilder result = new StringBuilder();

        for (int row = 0; row < GRAPH_HEIGHT; row++) {

            for (int col = 0; col < GRAPH_WIDTH; col++) {
                result.append(graph[row][col]);
            }

            result.append('\n');
        }

        return result.toString();
    }
}