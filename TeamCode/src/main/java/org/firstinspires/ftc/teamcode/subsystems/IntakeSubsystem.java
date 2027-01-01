package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

/**
 * The main intake roller.
 *
 *   intake.in();    intake.out();    intake.stop();
 *
 * The intake keeps doing the last thing it was told until it is told something else.
 *
 * Robot configuration name: "intakeMotor".
 */
public class IntakeSubsystem {

    public final DcMotorEx motor;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, INTAKE);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /** Pull game pieces in. */
    public void in() {
        motor.setPower(0.8);
    }

    /** Push game pieces back out. */
    public void out() {
        motor.setPower(-0.8);
    }

    public void stop() {
        motor.setPower(0.0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake Power", motor.getPower());
    }
}


