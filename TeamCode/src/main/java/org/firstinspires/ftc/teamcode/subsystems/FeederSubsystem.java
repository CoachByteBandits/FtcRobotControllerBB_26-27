
package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;



/**
 * The two servos that feed the shooter: the gate and the kicker.
 *
 *   feeder.openGate();       // gate out, kicker left where it is
 *   feeder.fire();           // gate out AND kicker out
 *   feeder.retract();        // both back in
 *   feeder.retractKicker();  // kicker in, gate left where it is
 *
 * Robot configuration names: "shooterGate", "kicker".
 */
public class FeederSubsystem {

    private Servo gate;
    private Servo kicker;

    public FeederSubsystem(HardwareMap hardwareMap) {
        gate   = hardwareMap.get(Servo.class, GATE);
        kicker = hardwareMap.get(Servo.class, KICKER);

        gate.setDirection(Servo.Direction.FORWARD);
        kicker.setDirection(Servo.Direction.REVERSE);

        retract();
    }

    public void openGate() {
        gate.setPosition(GATE_OUT);
    }

    public void fire() {
        gate.setPosition(GATE_OUT);
        kicker.setPosition(KICKER_OUT);
    }

    public void retract() {
        gate.setPosition(GATE_IN);
        kicker.setPosition(KICKER_IN);
    }

    public void retractKicker() {
        kicker.setPosition(KICKER_IN);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter Gate Position", gate.getPosition());
        telemetry.addData("Kicker Position", kicker.getPosition());
    }
}


