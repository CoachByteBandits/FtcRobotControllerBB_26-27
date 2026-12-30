package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants;

public class LEDLightStripSubsystem {

    private Servo ledStrip;

    public LEDLightStripSubsystem(HardwareMap hardwareMap) {
        ledStrip = hardwareMap.get(
                Servo.class,
                ByteBanditsConstants.LEDLIGHTSTRIP
        );

        // Turn LED strip ON
        ledStrip.setPosition(ByteBanditsConstants.LED_STRIP_ON);
    }
}