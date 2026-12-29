package org.firstinspires.ftc.teamcode.unittest;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;

/**
 * Limelight unit test. Nothing moves: point the camera at AprilTags.
 *
 *   X          = switch which alliance we pretend to be (RED / BLUE)
 *   dpad up/dn = next / previous pipeline (0, 1, 2)
 *
 * WHAT TO CHECK
 *   1. "LL Connected" is true. If not: USB cable, and the name "limelight" in the configuration.
 *   2. With a tag in view, "LL Valid Target" is true and the tag's ID is listed.
 *   3. Move a tag to the camera's RIGHT. Its tx must be POSITIVE. (The turret's auto-aim
 *      sign depends on this, so write down what you see.)
 *   4. "Sees MY Alliance Tag" is true only for your alliance's tag IDs. Check the ID ranges
 *      in LimelightSubsystem.hasMyAllianceTags() against the game manual.
 *   5. Cover the lens: "LL Valid Target" should go false right away.
 */
@Disabled
@TeleOp(name = "Limelight UT", group = "Unit Test")
public class UnitTestLimelight extends LinearOpMode {

    @Override
    public void runOpMode() {
        LimelightSubsystem vision = new LimelightSubsystem(hardwareMap,LIMELIGHT);
        vision.start();

        char alliance = DEFAULT_ALLIANCE;
        boolean prevX = false;
        boolean prevUp = false;
        boolean prevDown = false;

        telemetry.addLine("Limelight UT ready.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.x && !prevX) {
                alliance = (alliance == RED_ALLIANCE)
                        ? BLUE_ALLIANCE
                        : RED_ALLIANCE;
            }
            if (gamepad1.dpad_up && !prevUp) {
                vision.setPipeline(Math.min(vision.getCurrentPipeline() + 1, 2));
            }
            if (gamepad1.dpad_down && !prevDown) {
                vision.setPipeline(Math.max(vision.getCurrentPipeline() - 1, 0));
            }
            prevX = gamepad1.x;
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;

            vision.update();   // once per loop, before reading anything

            telemetry.addData("Alliance (X to switch)",
                    alliance == RED_ALLIANCE ? "RED" : "BLUE");
            telemetry.addData("Sees MY Alliance Tag", vision.hasMyAllianceTags(alliance));
            //telemetry.addData("MY Alliance Tag tx", "%.1f deg", vision.getAllianceTx(alliance));
            vision.addTelemetry(telemetry);

            int tagCount = 0;
            for (LLResultTypes.FiducialResult tag : vision.getFiducialResults()) {
                telemetry.addData("Tag ID " + tag.getFiducialId(),
                        "tx %.1f deg", tag.getTargetXDegrees());
                tagCount++;
            }
            telemetry.addData("Tags In View", tagCount);
            telemetry.update();
        }

        vision.stop();
    }
}
