package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.CYAN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GREEN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.RED;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;


import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * The RGB light that tells the drivers whether the shooter is ready.
 *
 *   rgb.showShooterStatus(shooter);    // call every loop
 *
 *   GREEN = shooter at target speed
 *   RED   = shooter too fast
 *   CYAN  = anything else (off, or still spinning up)
 *
 * Robot configuration name: "rgbFW".
 */
public class RgbIndicator {

    private final Servo light;
    private String status = "CYAN - NOT AT TARGET";
    private double previousPosition = RGB_OFF;

    public RgbIndicator(HardwareMap hardwareMap) {
        light = hardwareMap.get(Servo.class, RGBFW);
        light.setPosition(CYAN);
    }


    public RgbIndicator(HardwareMap hardwareMap, String name) {
        light = hardwareMap.get(Servo.class, name);
        light.setPosition(RGB_OFF);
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

    public void turnOff(){
        previousPosition = light.getPosition();
        light.setPosition(RGB_OFF);
    }

    public void turnOn(){
        light.setPosition(previousPosition);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("RGB Status", status);
    }
}