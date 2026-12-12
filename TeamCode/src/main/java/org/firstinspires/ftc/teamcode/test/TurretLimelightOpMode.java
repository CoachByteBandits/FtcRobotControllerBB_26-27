package org.firstinspires.ftc.teamcode.test;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;

@TeleOp(name = "Turret Limelight Auto-Aim", group = "Test")
public class TurretLimelightOpMode extends LinearOpMode {

    // 1. Hardware constants — adjust to match your exact setup
    MagnetLimitSubsystem limit;
    static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    // 2. Software rotation limits & tuning
    static final double MIN_ANGLE_DEG = -35.0;
    static final double MAX_ANGLE_DEG =  35.0;
    static final double MAX_POWER     =    0.3;
    static final double AIM_TOLERANCE =    1.0; // Deadband in degrees to prevent jitter
    static final int    PIPELINE_INDEX =   0;   // Your AprilTag or color pipeline index

    private DcMotor turretMotor;
    private Limelight3A limelight;
    private double targetAngleDeg = 0.0;

    @Override
    public void runOpMode() {
        turretMotor = hardwareMap.get(DcMotor.class, "turret");
        limit = new MagnetLimitSubsystem(hardwareMap, "limit");
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Zero the encoder at your physical starting alignment
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Initialize Limelight 3A (name must match your Robot Config)
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.start(); // Start polling frames

        telemetry.addLine("Turret & Limelight ready.");

        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
            telemetry.addData("Current Degree: ", currentAngleDeg);
            telemetry.update();
            // Hold Right Bumper to auto-track with Limelight
            if (gamepad1.rightBumperWasPressed()) {
                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid()) {
                    double tx = result.getTx(); // Horizontal offset in degrees

                    // Only update target if outside deadband to avoid oscillation
                    if (Math.abs(tx) > AIM_TOLERANCE) {
                        // Flip "+ tx" to "- tx" if the turret turns away from the target
                        targetAngleDeg = currentAngleDeg - tx;
                    }
                }
                else{
                    targetAngleDeg = 0;
                    turretMotor.setPower(0.0);
                }


            } else {
                // Manual fallback controls when not auto-aiming
                if (gamepad1.a) {
                    targetAngleDeg = 0.0;
                } else if (gamepad1.x) {
                    targetAngleDeg = -90.0;
                } else if (gamepad1.b) {
                    targetAngleDeg = 90.0;
                }
            }

            // Clamp target angle to safe travel limits
            targetAngleDeg = Range.clip(targetAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);

            // Command motor
            int targetTicks = (int) Math.round(targetAngleDeg * TICKS_PER_DEGREE);
            turretMotor.setTargetPosition(targetTicks);
            turretMotor.setPower(MAX_POWER);

            telemetry.addData("Auto-Aim Active", gamepad1.right_bumper);
            telemetry.addData("Target Ticks: ", targetTicks);
            telemetry.addData("Target Angle (deg)", "%.1f", targetAngleDeg);
            telemetry.addData("Current Angle (deg)", "%.1f", currentAngleDeg);
            telemetry.update();
        }

        limelight.stop(); // Stop polling when OpMode ends
    }
}
