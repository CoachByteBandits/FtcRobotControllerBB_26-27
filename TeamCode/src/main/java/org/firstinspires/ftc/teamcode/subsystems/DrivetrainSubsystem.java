
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

/**
 * The mecanum drivetrain: four drive motors and the math that turns
 * "forward / strafe / turn" into a power for each wheel.
 *
 * HOW TO USE IT IN ANY OPMODE
 *
 *   DrivetrainSubsystem drive = new DrivetrainSubsystem(hardwareMap);   // in init
 *
 *   // TeleOp, every loop:
 *   drive.driveWithGamepad(gamepad1);
 *
 *   // Autonomous, or any time you want to choose the numbers yourself:
 *   drive.drive(0.5, 0, 0);     // forward at half power
 *   drive.drive(0, 0.5, 0);     // strafe right
 *   drive.drive(0, 0, 0.3);     // turn right
 *   drive.stop();
 *
 * Robot configuration names: "leftFrontDrive", "leftBackDrive",
 * "rightFrontDrive", "rightBackDrive".
 */
public class DrivetrainSubsystem {

    public final DcMotorEx leftFrontDrive;
    public final DcMotorEx leftBackDrive;
    public final DcMotorEx rightFrontDrive;
    public final DcMotorEx rightBackDrive;

    // The last powers sent to the wheels, kept for telemetry.
    private double leftFrontPower, rightFrontPower, leftBackPower, rightBackPower;
    public DrivetrainSubsystem(HardwareMap hardwareMap) {

        leftFrontDrive  = hardwareMap.get(DcMotorEx.class, LEFTFRONT);
        leftBackDrive   = hardwareMap.get(DcMotorEx.class, LEFTBACK);
        rightFrontDrive = hardwareMap.get(DcMotorEx.class, RIGHTFRONT);
        rightBackDrive  = hardwareMap.get(DcMotorEx.class, RIGHTBACK);

        // Left side is mirrored, so it runs in reverse to make "positive" mean forward on all four.
        leftFrontDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    /**
     * Drive from the gamepad sticks. Call every loop in TeleOp.
     * Left stick: forward/back and strafe. Right stick: turn.
     */
    public void driveWithGamepad(Gamepad gamepad) {
        double axial   = -gamepad.left_stick_y;   // pushing the stick forward gives a negative y
        double lateral =  gamepad.left_stick_x;
        double yaw     =  gamepad.right_stick_x;
        drive(axial, lateral, yaw);
    }

    /**
     * Drive with three numbers, each from -1 to 1.
     *
     * @param axial   forward (+) or backward (-)
     * @param lateral strafe right (+) or left (-)
     * @param yaw     turn right (+) or left (-)
     */
    public void drive(double axial, double lateral, double yaw) {
        leftFrontPower  = axial + lateral + yaw;
        rightFrontPower = axial - lateral - yaw;
        leftBackPower   = axial - lateral + yaw;
        rightBackPower  = axial + lateral - yaw;

        // If any wheel would need more than full power, shrink all four by the same amount
        // so the robot still moves in the direction that was asked for.
        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower   /= max;
            rightBackPower  /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    /** Stop all four wheels. */
    public void stop() {
        drive(0, 0, 0);
    }

    /** Adds the wheel powers to the Driver Station. The OpMode still calls telemetry.update(). */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("FL Wheel", "%.2f", leftFrontPower);
        telemetry.addData("FR Wheel", "%.2f", rightFrontPower);
        telemetry.addData("BL Wheel", "%.2f", leftBackPower);
        telemetry.addData("BR Wheel", "%.2f", rightBackPower);
    }
}
