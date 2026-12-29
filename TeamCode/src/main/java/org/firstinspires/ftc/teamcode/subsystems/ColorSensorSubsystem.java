package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

/**
 * The two color sensors that look for pollen.
 *
 *   pollen.update();                 // once every loop
 *   pollen.shooterSeesPollen();      // what each sensor sees right now
 *   pollen.intakeSeesPollen();
 *   pollen.getStatus();              // message, changes only after a steady reading
 *
 * Robot configuration names: "shooterColor" and "intakeColor".
 */
public class ColorSensorSubsystem {

    /** One color sensor and its latest reading. */
    private static class Sensor {
        private final NormalizedColorSensor device;
        private final float[] hsv = new float[3];   // hue, saturation, value
        private boolean seesPollen = false;

        Sensor(HardwareMap hardwareMap, String name) {
            device = hardwareMap.get(NormalizedColorSensor.class, name);
            device.setGain(POLLEN_GAIN);
        }

        void read() {
            NormalizedRGBA colors = device.getNormalizedColors();
            Color.colorToHSV(colors.toColor(), hsv);
            seesPollen = hsv[0] >= POLLEN_MIN_HUE && hsv[0] <= POLLEN_MAX_HUE
                    && hsv[1] >= POLLEN_MIN_SATURATION
                    && hsv[2] >= POLLEN_MIN_VALUE;
        }

        void addTelemetry(Telemetry telemetry, String label) {
            telemetry.addData(label + " Pollen", seesPollen ? "DETECTED (yellow)" : "not detected");
            telemetry.addData(label + " Hue", "%.1f", hsv[0]);
            telemetry.addData(label + " Saturation", "%.2f", hsv[1]);
            telemetry.addData(label + " Value", "%.2f", hsv[2]);
        }
    }

    private final Sensor shooter;
    private final Sensor intake;
    private final ElapsedTime holdTimer = new ElapsedTime();
    private int lastCount = -1;   // number of sensors that saw pollen on the last loop
    private String status = "Checking...";

    public ColorSensorSubsystem(HardwareMap hardwareMap) {
        shooter = new Sensor(hardwareMap, SHOOTERCOLOR);
        intake = new Sensor(hardwareMap, INTAKECOLOR);
    }

    /** Read both sensors and update the status. Call once every loop. */
    public void update() {
        shooter.read();
        intake.read();
        int count = (shooter.seesPollen ? 1 : 0) + (intake.seesPollen ? 1 : 0);

        // Restart the timer whenever the number of detections changes
        if (count != lastCount) {
            holdTimer.reset();
            lastCount = count;
        }

        if (holdTimer.seconds() > POLLEN_HOLD_SECONDS) {
            if (count == 2) {
                status = "At least 4 pollen are in the robot.";
            } else if (count == 1) {
                status = "Less than 4 pollen are in the robot.";
            } else {
                status = "No pollen is in the intake.";
            }
        }
    }

    public boolean shooterSeesPollen() {
        return shooter.seesPollen;
    }

    public boolean intakeSeesPollen() {
        return intake.seesPollen;
    }

    public String getStatus() {
        return status;
    }

    public void addTelemetry(Telemetry telemetry) {
        shooter.addTelemetry(telemetry, "Shooter");
        intake.addTelemetry(telemetry, "Intake");
        telemetry.addData("Status", status);
    }
}