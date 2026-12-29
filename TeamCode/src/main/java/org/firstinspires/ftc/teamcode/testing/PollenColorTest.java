package org.firstinspires.ftc.teamcode.testing;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;
@Disabled
@TeleOp(name = "Pollen Color Test", group = "Test")
public class PollenColorTest extends LinearOpMode {
    private static final float MIN_HUE = 80; // Originally 40
    private static final float MAX_HUE = 115; // Originally 70
    private static final float MIN_SATURATION = 0.50f;  //originally 0.45f
    private static final float MIN_VALUE = 0.02f; // Originally 0.15f
    private static final float GAIN = 12; // Originally 2
    private static final double HOLD_SECONDS = 2.0;

    @Override
    public void runOpMode() {
        // Names must match your robot configuration
        NormalizedColorSensor shooterColor = hardwareMap.get(NormalizedColorSensor.class, "shooterColor");
        NormalizedColorSensor intakeColor = hardwareMap.get(NormalizedColorSensor.class, "intakeColor");
        shooterColor.setGain(GAIN);
        intakeColor.setGain(GAIN);

        telemetry.addLine("Ready. Press START.");
        telemetry.update();
        waitForStart();

        ElapsedTime holdTimer = new ElapsedTime();
        int lastCount = -1; // number of sensors that saw pollen on the last loop
        String pollenStatus = "Checking...";

        while (opModeIsActive()) {
            boolean shooterSees = checkSensor("Shooter", shooterColor);
            boolean intakeSees = checkSensor("Intake", intakeColor);
            int count = (shooterSees ? 1 : 0) + (intakeSees ? 1 : 0);

            // Restart the timer whenever the number of detections changes
            if (count != lastCount) {
                holdTimer.reset();
                lastCount = count;
            }

            if (holdTimer.seconds() > HOLD_SECONDS) {
                if (count == 2) {
                    pollenStatus = "At least 4 pollen are in the robot.";
                } else if (count == 1) {
                    pollenStatus = "Less than 4 pollen are in the robot.";
                } else {
                    pollenStatus = "No pollen is in the intake.";
                }
            }

            telemetry.addData("Status", pollenStatus);
            telemetry.update();
        }
    }

    // Reads one sensor and adds its results to telemetry
    private boolean checkSensor(String label, NormalizedColorSensor sensor) {
        float[] hsv = new float[3]; // hue, saturation, value
        NormalizedRGBA colors = sensor.getNormalizedColors();
        Color.colorToHSV(colors.toColor(), hsv);

        boolean isPollen = hsv[0] >= MIN_HUE && hsv[0] <= MAX_HUE
                && hsv[1] >= MIN_SATURATION
                && hsv[2] >= MIN_VALUE;

        telemetry.addData(label + " Pollen", isPollen ? "DETECTED (yellow)" : "not detected");
        telemetry.addData(label + " Hue", "%.1f", hsv[0]);
        telemetry.addData(label + " Saturation", "%.2f", hsv[1]);
        telemetry.addData(label + " Value", "%.2f", hsv[2]);
        return isPollen;
    }
}