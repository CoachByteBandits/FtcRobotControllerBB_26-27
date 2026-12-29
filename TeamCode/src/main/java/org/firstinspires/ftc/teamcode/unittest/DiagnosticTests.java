package org.firstinspires.ftc.teamcode.unittest;


import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
/**
 * Robot Diagnostic test. Checks all robot subsystems
 *
 * Checks
 *  1. Gamepad1 X -> Drive Train (forward, backward, strafe left, strafe right)
 *  2. Gamepad1 A ->Flower
 *  3. Gamepad1 B ->Intake
 *  4. Gamepad1 Y ->Turret
 *  5. Gamepad1 Dpad Up ->Shooter
 *  6. Gamepad1 Dpad Down -> Limelight
 *  7. Gamepad1 Dpad Left -> RGB FW
 *  8. Gamepad1 Dpad Right -> RGB LL
 *  9. Gamepad1 Guide /Home -> Test All
 *
 *
 */
@Disabled
@TeleOp(name = "Diagnostic Test", group = "Unit Test")
public class DiagnosticTests extends LinearOpMode {
    private static final double WHEEL_TEST_POWER = 0.3;
    private static final double NUDGE_DEG = 5.0;

    private boolean lastX = false;
    private boolean lastDown = false;
    private boolean lastGuide = false;
    private boolean showLimelight = false;


    @Override
    public void runOpMode() {
        DrivetrainSubsystem dt = new DrivetrainSubsystem(hardwareMap);
        FlowerSubsystem flower = new FlowerSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        TurretSubsystem turret = new TurretSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        LimelightSubsystem vision = new LimelightSubsystem(hardwareMap, LIMELIGHT);
        vision.start();
        RgbIndicator rgbFW = new RgbIndicator(hardwareMap,RGBFW);
        RgbIndicator rgbLL = new RgbIndicator(hardwareMap, RGBCAM);

        telemetry.addLine("Ready to start Diagnostic testing ");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // True only on the loop where Guide is first pressed
            boolean testAll = gamepad1.guide && !lastGuide;
            lastGuide = gamepad1.guide;

            if (gamepad1.x && !lastX || testAll) {
                double p = WHEEL_TEST_POWER;
                dt.drive(p, 0, 0);

                sleep(1000);   // forward

                dt.drive(-p, 0, 0);
                sleep(1000);   // backward

                dt.drive(0, -p, 0);
                sleep(1000);   // strafe left

                dt.drive(0, p, 0);
                sleep(1000);   // strafe right
                dt.stop();
            }
            lastX = gamepad1.x;

            if (gamepad1.a || testAll) {
                flower.lower();
                while (opModeIsActive() && flower.getState() != FlowerSubsystem.State.IDLE) flower.update();

                sleep(500);

                flower.raise();
                while (opModeIsActive() && flower.getState() != FlowerSubsystem.State.IDLE) flower.update();

                flower.addTelemetry(telemetry);
                telemetry.update();
            }

            if (gamepad1.b || testAll) {
                intake.in();
                sleep(1000);
                intake.out();
                sleep(1000);
                intake.stop();
            }

            if (gamepad1.y || testAll) {
                turret.nudge(NUDGE_DEG);
                sleep(500);
                turret.nudge(-NUDGE_DEG);
                turret.home(this);
            }

            if (gamepad1.dpad_up || testAll) {
                shooter.setTargetVelocity(1000);
                shooter.update();
                sleep(500);

                shooter.setTargetVelocity(-1000);
                shooter.update();
                sleep(500);

                shooter.setTargetVelocity(0);
                shooter.update();
            }

            if (gamepad1.dpad_down && !lastDown || testAll) {   // press to turn on/off
                showLimelight = !showLimelight;
            }
            lastDown = gamepad1.dpad_down;

            if (showLimelight) {
                vision.update();
                vision.addTelemetry(telemetry);
            }

            if (gamepad1.dpad_left || testAll) {
                rgbFW.setColor(CYAN);
                sleep(1000);
                rgbFW.setColor(GREEN);
                sleep(1000);
                rgbFW.setColor(RED);
            }

            if(gamepad1.dpad_right||testAll){
                rgbLL.setColor(RED);
                sleep(1000);
                rgbLL.setColor(RGB_OFF);
                sleep(1000);
                rgbLL.setColor(BLUE);
            }

            telemetry.update();
        }

        dt.stop();
        vision.stop();
    }
}