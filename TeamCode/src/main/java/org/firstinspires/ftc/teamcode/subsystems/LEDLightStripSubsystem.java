package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants;

public class LEDLightStripSubsystem {
    private Servo ledStrip;
    private ElapsedTime timer = new ElapsedTime();

    public LEDLightStripSubsystem(HardwareMap hardwareMap) {
        ledStrip = hardwareMap.get(Servo.class, ByteBanditsConstants.LEDLIGHTSTRIP);
    }

    public void LEDPower(){
        // Turn LED strip ON
        ledStrip.setPosition(ByteBanditsConstants.LED_STRIP_1);
        if (timer.milliseconds() >= 2000) {
            ledStrip.setPosition(ByteBanditsConstants.LED_STRIP_0);
        }
    }
}