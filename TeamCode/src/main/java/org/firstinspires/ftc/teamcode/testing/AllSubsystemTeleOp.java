package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.BLUE_ALLIANCE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.DEFAULT_ALLIANCE;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.RED_ALLIANCE;
import static org.firstinspires.ftc.teamcode.subsystems.Robot.*;

public class AllSubsystemTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {


        waitForStart();

        while (opModeIsActive()){

        }
    }
    private char chooseAlliance() {
        char alliance = DEFAULT_ALLIANCE;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_left)  alliance = BLUE_ALLIANCE;
            if (gamepad1.dpad_right) alliance = RED_ALLIANCE;
            if (gamepad1.right_bumper) break;

            telemetry.addData("Alliance", allianceName(alliance));
            telemetry.addLine("dpad LEFT = BLUE    dpad RIGHT = RED");
            telemetry.addLine("RIGHT BUMPER = lock in (turret will then home)");
            telemetry.update();
        }
        return alliance;
    }

    private static String allianceName(char alliance) {
        return alliance == RED_ALLIANCE ? "RED" : "BLUE";
    }
}
