package org.firstinspires.ftc.teamcode.unittest;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;
import org.firstinspires.ftc.teamcode.subsystems.*;
/**
 * Robot Diagnostic test. Checks all robot subsystems
 *
 * Checks
 *  1. Gamepad1 X -> Drive Train
 *  2. Gamepad1 A ->Flower
 *  3. Gamepad1 B ->Intake
 *  4. Gamepad1 Y ->Turret
 *  5. Gamepad1 Dpad Up ->Shooter
 *  6. Gamepad1 Dpad Down -> Limelight
 *  7. Gamepad1 Dpad Left -> RGB
 *  8. Gamepad1 Guide /Home -> Test All
 *
 *
 */
@TeleOp(name = "Diagnostic Test", group = "Unit Test")
public class DiagnosticTests extends LinearOpMode {
    private static final double WHEEL_TEST_POWER = 0.3;
    int speedStep = 5;

    @Override
    public void runOpMode() {
        DrivetrainSubsystem dt = new DrivetrainSubsystem(hardwareMap);
        telemetry.addLine("Ready to start Diagnostic testing ");
        waitForStart();

        while (opModeIsActive()) {
            if(gamepad1.x){
                dt.leftFrontDrive.setPower(WHEEL_TEST_POWER);
                dt.rightFrontDrive.setPower(WHEEL_TEST_POWER);
                dt.leftBackDrive.setPower(WHEEL_TEST_POWER);
                dt.rightBackDrive.setPower(WHEEL_TEST_POWER);
                double axial   = 10;
                double lateral =  10;
                double yaw     = 10;
                double max = Math.max(1.0, Math.abs(axial) + Math.abs(lateral) + Math.abs(yaw));
                double scale = (speedStep / 5.0) / max;

                dt.drive(axial * scale, lateral * scale, yaw * scale);
                dt.addTelemetry(telemetry);

            }

            telemetry.update();
        }

        dt.stop();
    }

}


