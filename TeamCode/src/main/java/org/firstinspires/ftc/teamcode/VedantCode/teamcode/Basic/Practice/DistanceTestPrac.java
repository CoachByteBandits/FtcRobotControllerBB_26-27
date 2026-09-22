package org.firstinspires.ftc.teamcode.VedantCode.teamcode.Basic.Practice;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.TestBenchCode.TestBenchDistance;
@TeleOp
public class DistanceTestPrac extends OpMode {

    TestBenchDistance bench= new TestBenchDistance();

    double distance;

    @Override
    public void init() {
        bench.init(hardwareMap);
    }

    @Override
    public void loop() {
        distance = bench.getDistance();

        if (distance<10){
            telemetry.addLine("This is to CLOSE");
        }
    }
}
