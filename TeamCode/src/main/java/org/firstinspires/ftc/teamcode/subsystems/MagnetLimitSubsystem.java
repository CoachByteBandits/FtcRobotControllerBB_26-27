package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;

public class MagnetLimitSubsystem {

    private TouchSensor sensor;

    public MagnetLimitSubsystem(HardwareMap hardwareMap, String name) {
        sensor = hardwareMap.get(TouchSensor.class, name);
    }

    // One‑line check you can call anywhere
    public boolean isTriggered() {
        return sensor.isPressed();
    }


}