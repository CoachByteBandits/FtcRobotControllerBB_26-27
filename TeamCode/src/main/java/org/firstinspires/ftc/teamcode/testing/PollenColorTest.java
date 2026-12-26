package org.firstinspires.ftc.teamcode.testing;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

@TeleOp(name = "Pollen Color Test", group = "Test")
public class PollenColorTest extends LinearOpMode {

    // Tune these using the values shown in telemetry
    private static final float MIN_HUE = 60;
    private static final float MAX_HUE = 100;
    private static final float MIN_SATURATION = 0.4f;
    private static final float MIN_VALUE = 0.1f;
    private static final float GAIN = 2;

    @Override
    public void runOpMode() {
        // Name must match your robot configuration
        NormalizedColorSensor colorSensor =
                hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        colorSensor.setGain(GAIN);

        float[] hsv = new float[3]; // hue, saturation, value

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            NormalizedRGBA colors = colorSensor.getNormalizedColors();
            Color.colorToHSV(colors.toColor(), hsv);

            boolean isPollen = hsv[0] >= MIN_HUE && hsv[0] <= MAX_HUE
                    && hsv[1] >= MIN_SATURATION
                    && hsv[2] >= MIN_VALUE;

            telemetry.addData("Pollen", isPollen ? "DETECTED (yellow)" : "not detected");
            telemetry.addData("Hue", "%.1f", hsv[0]);
            telemetry.addData("Saturation", "%.2f", hsv[1]);
            telemetry.addData("Value", "%.2f", hsv[2]);
            telemetry.update();
        }
    }
}