package org.firstinspires.ftc;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@TeleOp(name = "ALRIGHT")
public class Copy extends LinearOpMode {

    private DcMotorEx shooter;
    private DcMotorEx intakeMotor;
    private Servo shooterGate;
    // private CRServo shooterFeeder;

    Telemetry dashboardTelemetry;

    private double targetVelocity = 1170;

    // Starting PIDF values
    private double P = 5.9;
    private double I = 3.035;
    private double D = 0.017;
    private double F = 1.98;

    private boolean fineMode = false;

    // Shooter gate positions
    static final double GATE_OUT = 0.2; // Gate Open
    static final double GATE_IN = 0.0; // Gate Closed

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
    //private static final int GRAPH_WIDTH = 40;
    // private static final int GRAPH_HEIGHT = 9;
    //  private static final double GRAPH_MAX = 2000.0;

    //   private double[] targetHistory = new double[GRAPH_WIDTH];
    //  private double[] actualHistory = new double[GRAPH_WIDTH];

    //  private int graphIndex = 0;
    //  private int graphCount = 0;

    // private ElapsedTime graphTimer = new ElapsedTime();




    @Override
    public void runOpMode() {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        dashboardTelemetry = FtcDashboard.getInstance().getTelemetry();

        shooter       = hardwareMap.get(DcMotorEx.class, "shooter");
        intakeMotor   = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        shooterGate   = hardwareMap.get(Servo.class, "shooterGate");
        // shooterFeeder = hardwareMap.get(CRServo.class, "shooterFeeder");

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        //    shooterFeeder.setDirection(CRServo.Direction.FORWARD);
        shooterGate.setPosition(GATE_IN); // Gate Closed

        // Apply starting PIDF values
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));

        double shooterRPM = (shooter.getVelocity() / 28) * 60;

        dashboardTelemetry.addData("shooter RPM", shooterRPM);
        telemetry.addData("shooter RPM2", "%.1f", shooterRPM);

        // PIDF Telemetry
        telemetry.addLine("Shooter PIDF Tuning");
        telemetry.addData("A shooter RPM", shooterRPM);
        // telemetry.addData("P", P);
        //     telemetry.addData("I", I);
        //     telemetry.addData("D", D);
        //    telemetry.addData("F", F);
        //    telemetry.addLine("Fine Mode: Hold left stick button to toggle");
        telemetry.update();

        waitForStart();
        // Start the sequence timer when the OpMode begins
        sequenceTimer.reset();
        // graphTimer.reset();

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

            // Variable I Adjustment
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

            if (gamepad1.right_stick_button){
                shooterGate.setPosition(GATE_OUT);
            }else{
                shooterGate.setPosition(GATE_IN);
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
//*/
            // Apply Shooter PIDF and Velocity
            shooter.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(P, I, D, F)
            );

            shooter.setVelocity(targetVelocity);

            // Intake and Gate Sequence
            switch (sequencePhase) {

                // PHASE 0:
                // First 7 seconds:
                // Intake at 1120, gate closed.
                case 0:
                    telemetry.addData("shooter direction 0-1", shooter.getDirection());
                    intakeMotor.setVelocity(1120);
                    shooterGate.setPosition(GATE_IN);

                    if (sequenceTimer.seconds() >= 5.0) {
                        sequencePhase = 1;
                        sequenceTimer.reset();
                    }
                    telemetry.addData("shooter direction 0-2", shooter.getDirection());
                    break;

                // PHASE 1:
                // Next 1 second:
                // Intake at full speed, gate closed.
                case 1:
                    telemetry.addData("shooter direction 1-1", shooter.getDirection());
                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_OUT);

                    if (sequenceTimer.seconds() >= 1.0) {
                        sequencePhase = 2;
                    }
                    telemetry.addData("shooter direction 1-2", shooter.getDirection());
                    break;

                // PHASE 2:
                // Intake stays at full speed.
                // Gate stays open indefinitely.
                // Shooter Feeder at full speed.
                case 2:
                    telemetry.addData("shooter direction 2-1", shooter.getDirection());
                    intakeMotor.setVelocity(2800);
                    shooterGate.setPosition(GATE_OUT);
                    telemetry.addData("shooter direction 2-2", shooter.getDirection());
                    //     shooterFeeder.setPower(1.0);
                    //    for (int i = 0; i < 4; i++) {

                    //      shooterFeeder.setPower(1.0); // Allow pollen through
                    //waitWithTelemetry(300);

                    //       shooterFeeder.setPower(0); // Stop pollen and allow flywheel to regain speed
                    // waitWithTelemetry(1000);
                    //    }
            }

            // Read Shooter Velocity
            double actualVelocity = shooter.getVelocity();
            double error = targetVelocity - actualVelocity;
            double errorPercent = 0;

            //  if (targetVelocity != 0) {
            //       errorPercent = (error / targetVelocity) * 100.0;
            //  }

            // Update Velocity Graph
            //       if (graphTimer.seconds() >= 0.2) {
//
            //              targetHistory[graphIndex] = targetVelocity;
            //            actualHistory[graphIndex] = actualVelocity;
//
            //              graphIndex = (graphIndex + 1) % GRAPH_WIDTH;
//
            //              if (graphCount < GRAPH_WIDTH) {
            //                graphCount++;
            //          }
            //        graphTimer.reset();
            //  }

            // Telemetry
            //   telemetry.addLine("Shooter Velocity");
            //    telemetry.addData("Target Velocity", "%.1f", targetVelocity);
            telemetry.addData("Actual Velocity", "%.1f", actualVelocity);
            telemetry.addData("A Actual Velocity", "%.1f", shooter.getVelocity());
            //    telemetry.addData("Velocity Error", "%.1f", error);
            //    telemetry.addData("Error Percent", "%.2f%%", errorPercent);

            //      telemetry.addLine();
            //    telemetry.addLine("PIDF Values");
            //  telemetry.addData("P", "%.4f", P);
            //telemetry.addData("I", "%.4f", I);
            //          telemetry.addData("D", "%.4f", D);
            //        telemetry.addData("F", "%.4f", F);
            //      telemetry.addData("Fine Mode", fineMode);

            telemetry.addLine();
            //        telemetry.addLine("Intake Sequence");
            //      telemetry.addData("Sequence Phase", sequencePhase);
            //    telemetry.addData("Sequence Time", "%.1f sec", sequenceTimer.seconds());
            //  telemetry.addData("Intake Command", sequencePhase == 0 ? 1120 : 2800);
            //telemetry.addData("Gate", sequencePhase == 2 ? "OPEN" : "CLOSED");

            telemetry.addLine();
            //          telemetry.addLine("Velocity Graph");
            //        telemetry.addLine("T = Target | A = Actual | * = Both");
            //      telemetry.addLine(createGraph());

            telemetry.update();
            sleep(50);
        }

        // Stop Motors When Opmode Ends
        shooter.setVelocity(0);
        shooter.setPower(0);
        intakeMotor.setVelocity(0);
        intakeMotor.setPower(0);
        shooterGate.setPosition(GATE_IN);
//    }
        // Create wait function
//    private void waitWithTelemetry(long durationMs) {
        ///      long endTime = System.currentTimeMillis() + durationMs;
//
        //       while (opModeIsActive()
        //              && !isStopRequested()
        ///            && System.currentTimeMillis() < endTime) {
        //      idle();
        //}
        //}

        // ASCII Velocity Graph

        //  private String createGraph() {

        //      char[][] graph = new char[GRAPH_HEIGHT][GRAPH_WIDTH];

        //      for (int row = 0; row < GRAPH_HEIGHT; row++) {
//            for (int col = 0; col < GRAPH_WIDTH; col++) {
        //            graph[row][col] = ' ';
        //         }
        //     }

        // for (int i = 0; i < graphCount; i++) {

        //   int historyIndex =
        //          (graphIndex - graphCount + i + GRAPH_WIDTH)
        //                 % GRAPH_WIDTH;

        //  double target = targetHistory[historyIndex];
        // double actual = actualHistory[historyIndex];

        // int targetRow = (int) Math.round(
        //         (target / GRAPH_MAX) * (GRAPH_HEIGHT - 1)
        // );

        //
        //          (actual / GRAPH_MAX) * (GRAPH_HEIGHT - 1)
        //   );

        // targetRow = Math.max(0, Math.min(GRAPH_HEIGHT - 1, targetRow));
        // actualRow = Math.max(0, Math.min(GRAPH_HEIGHT - 1, actualRow));

        //     targetRow = GRAPH_HEIGHT - 1 - targetRow;
        //     actualRow = GRAPH_HEIGHT - 1 - actualRow;

        //   graph[targetRow][i] = 'T';

        //      if (graph[actualRow][i] == 'T') {
        //              graph[actualRow][i] = '*';
        //        } else {
        //            graph[actualRow][i] = 'A';
        //        }
        //    }

        //  StringBuilder result = new StringBuilder();

        //  for (int row = 0; row < GRAPH_HEIGHT; row++) {

        //      for (int col = 0; col < GRAPH_WIDTH; col++) {
        //           result.append(graph[row][col]);
        //       }

        //       result.append('\n');
        //   }

        //   return result.toString();
    }
}