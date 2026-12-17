package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretShooterSubsystem;

@TeleOp(name = "BIOBUZZ Turret Shooter", group = "Test")
public class BioBuzzTurretOpMode extends LinearOpMode {

    private LimelightSubsystem vision;
    private TurretShooterSubsystem turretShooter;
    private double presetAngleDeg = 0.0;

    @Override
    public void runOpMode() {
        vision = new LimelightSubsystem(hardwareMap, "limelight");
        // Pass 'R' for Red or 'B' for Blue; adjust flywheel direction to match physical wiring
        turretShooter = new TurretShooterSubsystem(
                hardwareMap, vision, 'R', DcMotorSimple.Direction.FORWARD);

        vision.start();
        telemetry.addLine("Ready - Press START to home turret.");
        telemetry.update();

        waitForStart();
        turretShooter.homeTurret(telemetry);

        while (opModeIsActive()) {
            vision.update();

            // 1. Turret Aiming (Hold Right Bumper for Limelight Auto-Aim)
            if (gamepad1.right_bumper) {
                turretShooter.autoAim();
            } else {
                if (gamepad1.a) presetAngleDeg = 0.0;
                else if (gamepad1.x){
                    presetAngleDeg = -15.0;
                }
                else if (gamepad1.b){
                    presetAngleDeg = 15.0;
                }

                turretShooter.holdAngle(presetAngleDeg);
            }

            // 2. Flywheel Speed Control (Right Trigger dynamically scales RPM by Limelight distance)
            if (gamepad1.right_trigger > 0.2) {
                turretShooter.spinFlywheelAuto();
            } else {
                turretShooter.stopFlywheel();
            }

            // 3. Firing (Y = manual pulse, Left Bumper = auto-fire when aimed + at RPM)
            if (gamepad1.y) {
                turretShooter.triggerFeedPulse();
            } else if (gamepad1.left_bumper) {
                turretShooter.autoFireWhenReady();
            }
            turretShooter.updateFeeder();

            turretShooter.sendTelemetry(telemetry);
            telemetry.update();
        }

        vision.stop();
    }
}