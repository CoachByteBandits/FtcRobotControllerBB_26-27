package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.TestBenchCode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TestBenchDCMotor {
    private DcMotor motor; //linearSlideMotor0

    public void init(HardwareMap hwMap) {
        motor = hwMap.get(DcMotor.class, "motor");
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setMotorSpeed(double speed){
        motor.setPower(speed);
    }
}
