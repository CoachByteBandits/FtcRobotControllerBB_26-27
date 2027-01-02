package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BANG_ENTER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BANG_EXIT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLYWHEEL;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.FLYWHEELBOOSTER;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GATE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GATE_IN;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.GATE_OUT;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.INTAKE;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Shooter Pure Bang Bang Test")
public class ShooterPureBBTest extends LinearOpMode {

    private DcMotorEx shooter;
    private DcMotorEx flywheelBooster;
    private DcMotor intake;
    private Servo shooterGate;

    private double targetVelocity = 1160.0;

    // BANG-BANG HYSTERESIS (ticks per second)
    // Full power turns ON below target - BANG_ENTER.
    // Full power turns OFF above target - BANG_EXIT.

    // Pure bang-bang output: full power or zero power.
    private static final double BANG_ON_POWER = 1.0;
    private static final double BANG_OFF_POWER = 0.0;

    // Each motor has its own hysteresis state.
    private boolean shooterBangOn = false;
    private boolean boosterBangOn = false;

    // Sequence timer
    private ElapsedTime sequenceTimer = new ElapsedTime();
    private int sequencePhase = 0;

    @Override
    public void runOpMode() {

        shooter = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        flywheelBooster = hardwareMap.get(DcMotorEx.class, FLYWHEELBOOSTER);
        intake = hardwareMap.get(DcMotor.class, INTAKE);
        shooterGate = hardwareMap.get(Servo.class, GATE);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelBooster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelBooster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setDirection(DcMotor.Direction.FORWARD);
        flywheelBooster.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.REVERSE);

        shooter.setPower(BANG_OFF_POWER);
        flywheelBooster.setPower(BANG_OFF_POWER);

        //region Init telemetry
        telemetry.addLine("Pure Bang-Bang Shooter Test");
        telemetry.addData("Target Velocity", "%.1f", targetVelocity);
        telemetry.addData("Bang Enter", "%.1f", BANG_ENTER);
        telemetry.addData("Bang Exit", "%.1f", BANG_EXIT);
        telemetry.addLine("RB: increase target | LB: decrease target");
        telemetry.update();
        //endregion

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {

            // Hold right bumper to increase target; left bumper to decrease it.
            boolean rightBumper = gamepad1.right_bumper;
            boolean leftBumper = gamepad1.left_bumper;

            if (rightBumper) {
                targetVelocity += 20.0;
            }

            if (leftBumper) {
                targetVelocity -= 20.0;
            }

            // Read measured velocities before updating each bang-bang state.
            double shooterActualVelocity = shooter.getVelocity();
            double boosterActualVelocity = flywheelBooster.getVelocity();

            double bangTurnOnVelocity = targetVelocity - BANG_ENTER;
            double bangTurnOffVelocity = targetVelocity - BANG_EXIT;

            // Shooter hysteresis.
            if (!shooterBangOn && shooterActualVelocity < bangTurnOnVelocity) {
                shooterBangOn = true;
            } else if (shooterBangOn && shooterActualVelocity > bangTurnOffVelocity) {
                shooterBangOn = false;
            }

            // Booster hysteresis (independent from shooter).
            if (!boosterBangOn && boosterActualVelocity < bangTurnOnVelocity) {
                boosterBangOn = true;
            } else if (boosterBangOn && boosterActualVelocity > bangTurnOffVelocity) {
                boosterBangOn = false;
            }

            // PURE BANG-BANG: no setVelocity() and no PIDF.
            shooter.setPower(shooterBangOn ? BANG_ON_POWER : BANG_OFF_POWER);
            flywheelBooster.setPower(boosterBangOn ? BANG_ON_POWER : BANG_OFF_POWER);

            double shooterError = targetVelocity - shooterActualVelocity;
            double boosterError = targetVelocity - boosterActualVelocity;

            double shooterErrorPercent = 0.0;
            double boosterErrorPercent = 0.0;

            if (targetVelocity != 0.0) {
                shooterErrorPercent = (shooterError / targetVelocity) * 100.0;
                boosterErrorPercent = (boosterError / targetVelocity) * 100.0;
            }
            //region TELEMETRY
            telemetry.addLine("PURE BANG-BANG CONTROL");
            telemetry.addData("Target Velocity", "%.1f", targetVelocity);
            telemetry.addData("Right Bumper", rightBumper);
            telemetry.addData("Left Bumper", leftBumper);

            telemetry.addLine();
            telemetry.addLine("SHOOTER");
            telemetry.addData("Actual Velocity", "%.1f", shooterActualVelocity);
            telemetry.addData("Velocity Error", "%.1f", shooterError);
            telemetry.addData("Error Percent", "%.2f%%", shooterErrorPercent);
            telemetry.addData("Bang-Bang State", shooterBangOn ? "ON - FULL POWER" : "OFF - ZERO POWER");
            telemetry.addData("Motor Power", "%.2f", shooterBangOn ? BANG_ON_POWER : BANG_OFF_POWER);

            telemetry.addLine();
            telemetry.addLine("FLYWHEEL BOOSTER");
            telemetry.addData("Actual Velocity", "%.1f", boosterActualVelocity);
            telemetry.addData("Velocity Error", "%.1f", boosterError);
            telemetry.addData("Error Percent", "%.2f%%", boosterErrorPercent);
            telemetry.addData("Bang-Bang State", boosterBangOn ? "ON - FULL POWER" : "OFF - ZERO POWER");
            telemetry.addData("Motor Power", "%.2f", boosterBangOn ? BANG_ON_POWER : BANG_OFF_POWER);

            telemetry.addLine();
            telemetry.addData("Turn ON below", "%.1f", bangTurnOnVelocity);
            telemetry.addData("Turn OFF above", "%.1f", bangTurnOffVelocity);

            telemetry.update();
            //endregion

            sleep(150);
            // Intake and Gate Sequence
            switch (sequencePhase) {

                // PHASE 0: First 7 seconds
                case 0:

                    intake.setPower(0.8);
                    shooterGate.setPosition(GATE_IN);

                    if (sequenceTimer.seconds() >= 7.0) {
                        sequencePhase = 1;
                        sequenceTimer.reset();
                    }

                    break;

                // PHASE 1: Next 1 second
                case 1:

                    intake.setPower(0.8);
                    shooterGate.setPosition(GATE_IN);

                    if (sequenceTimer.seconds() >= 1.0) {
                        sequencePhase = 2;
                    }

                    break;

                // PHASE 2: Intake full speed, gate open
                case 2:
                    intake.setPower(0.8);
                    shooterGate.setPosition(GATE_OUT);

                    break;
            }
        }

        // Stop both motors when the OpMode ends.
        shooter.setPower(0.0);
        flywheelBooster.setPower(0.0);
        intake.setPower(0.0);
    }
}
