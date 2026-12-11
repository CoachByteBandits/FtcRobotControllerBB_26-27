
package org.firstinspires.ftc.teamcode.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Shooter Test Velocity")
public class AutoShooterTestVel extends LinearOpMode {

    private DcMotorEx shooter;
    private DcMotorEx intakeMotor;
    private Servo shooterGate;
    private CRServo shooterFeeder;

    private static final double TICKS_PER_REV = 28.0;

    // Shooter settings
    private static final double TARGET_VELOCITY = 1150;

    // Intake settings
    private static final double INTAKE_START_VELOCITY = 1120;
    private static final double INTAKE_FULL_VELOCITY = 2800;

    // Shooter gate positions
    private static final double GATE_OUT = 0.2;
    private static final double GATE_IN = 0.0;

    // Sequence timer
    private ElapsedTime sequenceTimer = new ElapsedTime();

    // Sequence phases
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

        shooter       = hardwareMap.get(DcMotorEx.class, "shooter");
        intakeMotor   = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        shooterGate   = hardwareMap.get(Servo.class, "shooterGate");
        shooterFeeder = hardwareMap.get(CRServo.class, "shooterFeeder");

        // Configure motors
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        shooterFeeder.setDirection(CRServo.Direction.FORWARD);

        // Shooter gate closed at start
        shooterGate.setPosition(GATE_IN);

        telemetry.addData("Target Velocity", TARGET_VELOCITY);
        telemetry.update();

        waitForStart();

        // Start timers
        sequenceTimer.reset();
        graphTimer.reset();

        // Start shooter at target velocity
        shooter.setVelocity(TARGET_VELOCITY);

        while (opModeIsActive()) {

            // Intake and Gate Sequence

            switch (sequencePhase) {

                // PHASE 0:
                // First 7 seconds:
                // Intake at 1120, gate closed.

                case 0:

                    intakeMotor.setVelocity(INTAKE_START_VELOCITY);
                    shooterGate.setPosition(GATE_IN);

                    if (sequenceTimer.seconds() >= 7.0) {
                        sequencePhase = 1;
                        sequenceTimer.reset();
                    }

                    break;


                // PHASE 1:
                // Next 1 second:
                // Intake at full speed, gate closed.

                case 1:

                    intakeMotor.setVelocity(INTAKE_FULL_VELOCITY);
                    shooterGate.setPosition(GATE_IN);

                    if (sequenceTimer.seconds() >= 1.0) {
                        sequencePhase = 2;
                    }

                    break;


                // PHASE 2:
                // Intake stays at full speed.
                // Gate stays open indefinitely.
                // Shooter Feeder at full speed

                case 2:

                    intakeMotor.setVelocity(INTAKE_FULL_VELOCITY);
                    shooterGate.setPosition(GATE_OUT);
                    shooterFeeder.setPower(1.0);

                    break;
            }

            // Read Shooter Velocity

            double actualVelocity = shooter.getVelocity();

            double rpm = (actualVelocity / TICKS_PER_REV) * 60.0;

            double error = TARGET_VELOCITY - actualVelocity;

            double errorPercent = 0;

            if (TARGET_VELOCITY != 0) {
                errorPercent = (error / TARGET_VELOCITY) * 100.0;
            }

            // Update Velocity Graph

            if (graphTimer.seconds() >= 0.2) {

                targetHistory[graphIndex] = TARGET_VELOCITY;
                actualHistory[graphIndex] = actualVelocity;

                graphIndex = (graphIndex + 1) % GRAPH_WIDTH;

                if (graphCount < GRAPH_WIDTH) {
                    graphCount++;
                }

                graphTimer.reset();
            }

            // Telemetry

            telemetry.addLine("Shooter Velocity");
            telemetry.addData("Target Velocity", "%.1f ticks/sec", TARGET_VELOCITY);
            telemetry.addData("Actual Velocity", "%.2f ticks/sec", actualVelocity);
            telemetry.addData("Shooter RPM","%.2f RPM", rpm);
            telemetry.addData("Velocity Error","%.2f ticks/sec", error);
            telemetry.addData("Error Percent","%.2f%%", errorPercent);

            telemetry.addLine();
            telemetry.addLine("Intake Sequence");
            telemetry.addData("Sequence Phase", sequencePhase);
            telemetry.addData("Sequence Time","%.1f sec", sequenceTimer.seconds());
            telemetry.addData("Intake Command", sequencePhase == 0 ? INTAKE_START_VELOCITY : INTAKE_FULL_VELOCITY);
            telemetry.addData("Shooter Gate", sequencePhase == 2 ? "OPEN" : "CLOSED");

            telemetry.addLine();
            telemetry.addLine("Velocity Graph");
            telemetry.addLine("T = Target | A = Actual | * = Both");
            telemetry.addLine(createGraph());
            telemetry.update();

            sleep(50);
        }

        // Stop Motors When Opmode Ends

        shooter.setVelocity(0);
        shooter.setPower(0);

        intakeMotor.setVelocity(0);
        intakeMotor.setPower(0);

        shooterGate.setPosition(GATE_IN);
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

            targetRow = Math.max(0,
                    Math.min(GRAPH_HEIGHT - 1, targetRow));

            actualRow = Math.max(0,
                    Math.min(GRAPH_HEIGHT - 1, actualRow));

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
