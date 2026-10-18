package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name="Pollen Test Auto")
public class PollenTestAuto extends LinearOpMode {

    private Limelight3A limelight;

    private DcMotor leftMotor;
    private DcMotor rightMotor;

    @Override
    public void runOpMode() {

        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        rightMotor.setDirection(DcMotor.Direction.REVERSE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.start();

        // Yellow / Pollen pipeline
        limelight.pipelineSwitch(2);

        sleep(1000);

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();

            boolean pollenDetected = result != null && result.isValid() && (result.getPipelineIndex() == 1 || result.getPipelineIndex() == 2 || result.getPipelineIndex() == 3) && result.getTa() > 0.2;

            if (pollenDetected) {

                if (pollenDetected) {

                    double tx = result.getTx();

                    double turn = -tx * 0.02;

                    leftMotor.setPower(0.30 + turn);
                    rightMotor.setPower(0.30 - turn);

                    telemetry.addLine("POLLEN DETECTED");
                    telemetry.addData("TX", tx);
                    telemetry.addData("TA", result.getTa());

                }

            } else {

                leftMotor.setPower(0);
                rightMotor.setPower(0);

                telemetry.addLine("NO POLLEN");
            }

            telemetry.update();
        }

        leftMotor.setPower(0);
        rightMotor.setPower(0);

        limelight.stop();
    }
}