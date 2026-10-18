package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "LL Debug- WORKING", group = "Debug")
public class ColorPipelineTest extends LinearOpMode {

    private Limelight3A limelight;

    @Override
    public void runOpMode() {

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        telemetry.addLine("Starting Limelight...");
        telemetry.update();

        limelight.start();

        // Force Pollen Pipeline
        limelight.pipelineSwitch(2);

        sleep(1000);

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();

            telemetry.addLine("----------------");

            if (result == null) {

                telemetry.addLine("RESULT = NULL");

            } else {

                telemetry.addData("Valid", result.isValid());
                telemetry.addData("Pipeline", result.getPipelineIndex());

                telemetry.addData("TX", result.getTx());
                telemetry.addData("TY", result.getTy());

                telemetry.addData("TA", result.getTa());

                telemetry.addData("Latency", result.getCaptureLatency());

            }

            telemetry.update();
        }

        limelight.stop();
    }
}