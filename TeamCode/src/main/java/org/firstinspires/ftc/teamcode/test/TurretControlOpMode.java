package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Position Control", group = "Turret")
public class TurretControlOpMode extends LinearOpMode {

    // 1. Hardware constants — adjust to match your exact setup
    static final double MOTOR_TICKS_PER_REV = 384.5; // 5203 435 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    // 2. Software rotation limits (protects wires from over-twisting)
    static final double MIN_ANGLE_DEG = -135.0;
    static final double MAX_ANGLE_DEG =  135.0;
    static final double MAX_POWER     =    0.5;

    private DcMotor turretMotor;
    private double targetAngleDeg = 0.0;

    @Override
    public void runOpMode() {
        turretMotor = hardwareMap.get(DcMotor.class, "turretMotor");

        // Reverse direction here if positive power moves the turret the wrong way
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Zero the encoder at your physical starting alignment
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        telemetry.addLine("Turret zeroed at 0 deg. Ready.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Preset angles on gamepad1 buttons
            if (gamepad1.a) {
                targetAngleDeg = 0.0;     // Center
            } else if (gamepad1.x) {
                targetAngleDeg = -90.0;   // Left 90°
            } else if (gamepad1.b) {
                targetAngleDeg = 90.0;    // Right 90°
            }

            // Fine manual adjustment with D-pad
            if (gamepad1.dpad_left) {
                targetAngleDeg -= 1.0;
            } else if (gamepad1.dpad_right) {
                targetAngleDeg += 1.0;
            }

            // Clamp target angle to safe travel limits
            targetAngleDeg = Range.clip(targetAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);

            // Convert angle to encoder ticks and command motor
            int targetTicks = (int) Math.round(targetAngleDeg * TICKS_PER_DEGREE);
            turretMotor.setTargetPosition(targetTicks);
            turretMotor.setPower(MAX_POWER);

            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
            telemetry.addData("Target Angle (deg)", "%.1f", targetAngleDeg);
            telemetry.addData("Current Angle (deg)", "%.1f", currentAngleDeg);
            telemetry.addData("Encoder Ticks", turretMotor.getCurrentPosition());
            telemetry.update();
        }
    }
}