package org.firstinspires.ftc.teamcode.unittest;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/**
 * Shooter unit test. THE FLYWHEEL SPINS: keep hands clear.
 *
 *   A                  = on at the selected preset speed
 *   X                  = off
 *   B                  = slow reverse (to clear a jam)
 *   dpad right / left  = next / previous preset in SHOOTER_SPEEDS
 *   dpad up / down     = target +10 / -10 ticks per second
 *
 * WHAT TO CHECK
 *   1. A spins the flywheel the SHOOTING direction. If not, flip SHOOTERFW_DIRECTION.
 *   2. "Bang-Bang" shows FULL POWER while far below target, then PIDF.
 *   3. "At Target" turns true and STAYS true. Write down "Time Until RGB Green".
 *   4. Measured velocity settles near the target without big swings. If it overshoots
 *      or hunts, tune SHOOTER_P / I / D / F and BANG_EXIT.
 */
@Disabled
@TeleOp(name = "ShooterTest UT", group = "Unit Test")
public class

UnitTestShooter extends LinearOpMode {

    private static final double REVERSE_SPEED = -300.0;
    private static final double STEP = 10.0;

    @Override
    public void runOpMode() {
        // Build subsystems INSIDE runOpMode. hardwareMap is still null when the class is created.
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);

        int preset = 0;
        boolean prevA = false, prevB = false, prevX = false;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;

        telemetry.addLine("Shooter UT ready. Flywheel spins when you press A.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // One press = one action.
            if (gamepad2.a && !prevA) {
                shooter.setTargetVelocity(SHOOTER_SPEEDS[preset]);
            }
            if (gamepad2.x && !prevX) {
                shooter.setTargetVelocity(0);
            }
            if (gamepad2.b && !prevB) {
                shooter.setTargetVelocity(REVERSE_SPEED);
            }
            if (gamepad2.dpad_right && !prevRight && preset < SHOOTER_SPEEDS.length - 1) {
                preset++;
                if (shooter.getTargetVelocity() > 0) shooter.setTargetVelocity(SHOOTER_SPEEDS[preset]);
            }
            if (gamepad2.dpad_left && !prevLeft && preset > 0) {
                preset--;
                if (shooter.getTargetVelocity() > 0) shooter.setTargetVelocity(SHOOTER_SPEEDS[preset]);
            }
            if (gamepad2.dpad_up && !prevUp && shooter.getTargetVelocity() > 0) {
                shooter.changeTargetVelocity(STEP);
            }
            if (gamepad2.dpad_down && !prevDown && shooter.getTargetVelocity() > STEP) {
                shooter.changeTargetVelocity(-STEP);
            }

            prevA = gamepad2.a;
            prevB = gamepad2.b;
            prevX = gamepad2.x;
            prevUp = gamepad2.dpad_up;
            prevDown = gamepad2.dpad_down;
            prevLeft = gamepad2.dpad_left;
            prevRight = gamepad2.dpad_right;

            shooter.update();   // every loop: this is what drives the motor

            telemetry.addData("Preset", "#%d = %.0f ticks/sec", preset + 1, SHOOTER_SPEEDS[preset]);
            telemetry.addData("At Target", shooter.isAtTarget());
            telemetry.addData("Too Fast", shooter.isTooFast());
            shooter.addTelemetry(telemetry);
            telemetry.update();
        }

        shooter.stop();
    }
}


