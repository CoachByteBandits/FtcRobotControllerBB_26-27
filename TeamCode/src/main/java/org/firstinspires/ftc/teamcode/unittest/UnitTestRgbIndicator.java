package org.firstinspires.ftc.teamcode.unittest;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants;
import org.firstinspires.ftc.teamcode.subsystems.RgbIndicator;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/**
 * RGB indicator unit test. THE FLYWHEEL SPINS in status mode: keep hands clear.
 *
 * STATUS MODE (default): the light follows the shooter, exactly as in a match.
 *   A = flywheel on at SHOOTER_SPEEDS[0]   expect CYAN while spinning up, then GREEN
 *   Y = drop the target to half speed      expect RED for a moment (flywheel is "too fast"),
 *                                          then GREEN once it slows to the new target
 *   X = flywheel off                       expect CYAN
 *
 * COLOR FINDER MODE (hold LEFT BUMPER): the flywheel stops and you set the light directly.
 *   dpad up / down = change the servo position by 0.005
 *   Use this to find the real position for each color, then copy the numbers into
 *   CYAN / GREEN / RED in ByteBanditsConstants.
 */
@Disabled
@TeleOp(name = "RgbIndicator UT", group = "Unit Test")
public class UnitTestRgbIndicator extends LinearOpMode {

    @Override
    public void runOpMode() {
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        RgbIndicator rgb = new RgbIndicator(hardwareMap);
        // Same device the RgbIndicator uses, fetched again so this test can set any color.
        Servo rawLight = hardwareMap.get(Servo.class, RGBFW);

        double rawPosition = 0.50;
        boolean prevUp = false;
        boolean prevDown = false;
        boolean prevA = false;
        boolean prevX = false;
        boolean prevY = false;

        telemetry.addLine("RgbIndicator UT ready. Light should be CYAN.");
        telemetry.addLine("Flywheel will spin when you press A.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean colorFinder = gamepad1.left_bumper;

            if (colorFinder) {
                if (shooter.isRunning()) {
                    shooter.setTargetVelocity(0);
                }
                if (gamepad1.dpad_up && !prevUp) {
                    rawPosition += 0.005;
                }
                if (gamepad1.dpad_down && !prevDown) {
                    rawPosition -= 0.005;
                }
                rawPosition = Range.clip(rawPosition, 0.0, 1.0);
                rawLight.setPosition(rawPosition);

                telemetry.addLine("COLOR FINDER MODE");
                telemetry.addData("Servo Position", "%.3f", rawPosition);

            } else {
                // Only change the target on the button PRESS, not every loop it is held.
                if (gamepad1.a && !prevA) {
                    shooter.setTargetVelocity(SHOOTER_SPEEDS[0]);
                }
                if (gamepad1.y && !prevY) {
                    shooter.setTargetVelocity(SHOOTER_SPEEDS[0] / 2.0);
                }
                if (gamepad1.x && !prevX) {
                    shooter.setTargetVelocity(0);
                }
                rgb.showShooterStatus(shooter);

                telemetry.addLine("STATUS MODE  (hold LB for color finder)");
                rgb.addTelemetry(telemetry);
            }

            shooter.update();

            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevA = gamepad1.a;
            prevX = gamepad1.x;
            prevY = gamepad1.y;

            telemetry.addData("Shooter Target", "%.0f ticks/sec", shooter.getTargetVelocity());
            telemetry.addData("Shooter Measured", "%.0f ticks/sec", shooter.getVelocity());
            telemetry.addData("At Target / Too Fast", "%b / %b", shooter.isAtTarget(), shooter.isTooFast());
            telemetry.update();
        }

        shooter.stop();
    }
}


