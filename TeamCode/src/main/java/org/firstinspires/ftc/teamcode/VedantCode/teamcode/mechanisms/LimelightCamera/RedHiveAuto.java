package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.HiveAutoBase;

@Autonomous(name = "Red Hive Auto")
public class RedHiveAuto extends HiveAutoBase {

    @Override
    protected HiveAutoBase.Alliance getAlliance() {
        return Alliance.RED;
    }

    @Override
    public void runOpMode() throws InterruptedException {

        initializeRobot();

        telemetry.addLine("Red Hive Auto Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            LLResultTypes.FiducialResult tag = findBestTag();

            if (tag != null) {

                alignToTag(tag);

            } else {

                search();
            }

            telemetry.update();
        }

        stopDrive();
    }
}