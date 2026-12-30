
package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class RgbIndicator {

    private final Servo light;
    private final DigitalChannel pollenLight1;
    private final DigitalChannel pollenLight2;
    private String status = "CYAN - NOT AT TARGET";
    private String pollenStatus = "OFF";

    public RgbIndicator(HardwareMap hardwareMap) {
        light = hardwareMap.get(Servo.class, RGBFW);
        light.setPosition(CYAN);

        pollenLight1 = hardwareMap.get(DigitalChannel.class, "pollenLight1");
        pollenLight2 = hardwareMap.get(DigitalChannel.class, "pollenLight2");
        pollenLight1.setMode(DigitalChannel.Mode.OUTPUT);
        pollenLight2.setMode(DigitalChannel.Mode.OUTPUT);
        pollenLight1.setState(false);
        pollenLight2.setState(false);
    }

    public RgbIndicator(HardwareMap hardwareMap, String name) {
        light = hardwareMap.get(Servo.class, name);
        light.setPosition(RGB_OFF);

        pollenLight1 = hardwareMap.get(DigitalChannel.class, "pollenLight1");
        pollenLight2 = hardwareMap.get(DigitalChannel.class, "pollenLight2");
        pollenLight1.setMode(DigitalChannel.Mode.OUTPUT);
        pollenLight2.setMode(DigitalChannel.Mode.OUTPUT);
        pollenLight1.setState(false);
        pollenLight2.setState(false);
    }

    public void setColor(double color) {
        light.setPosition(color);
    }
    public void showShooterStatus(ShooterSubsystem shooter) {
        if (shooter.isTooFast()) {
            light.setPosition(RED);
            status = "RED - TOO FAST";
        } else if (shooter.isAtTarget()) {
            light.setPosition(GREEN);
            status = "GREEN - AT TARGET";
        } else {
            light.setPosition(CYAN);
            status = "CYAN - NOT AT TARGET";
        }
    }

    // Pollen RGB indicators
    public void showPollenStatus(boolean intakeColor, boolean shooterColor) {
        if (intakeColor && shooterColor) {
            pollenLight1.setState(true);
            pollenLight2.setState(true);
            pollenStatus = "INTAKE IS FULL";
        } else if (intakeColor || shooterColor) {
            pollenLight1.setState(true);
            pollenLight2.setState(true);
            pollenStatus = "Less than 4 pollen";
        } else {
            // Neither sensor detects pollen
            pollenLight1.setState(false);
            pollenLight2.setState(false);
            pollenStatus = "No pollen";
        }
    }

    // Telemetry
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter RGB", status);
        telemetry.addData("Pollen RGB", pollenStatus);
    }
}