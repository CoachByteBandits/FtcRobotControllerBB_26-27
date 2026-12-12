package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;


//TURRET CODE WITH LL
@TeleOp(name = "TurretCode2", group = "Test")
public class TurretCode2 extends LinearOpMode {

    static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 435 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;
    private double currTicks;

    private DcMotor turretMotor;

    @Override
    public void runOpMode(){

        turretMotor = hardwareMap.get(DcMotor.class, "turret");
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        MagnetLimitSubsystem limit = new MagnetLimitSubsystem(hardwareMap, "limit");

        waitForStart();

        while (opModeIsActive()) {
            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;

            if (gamepad1.right_bumper) {
                turretMotor.setPower(-0.2);
                if(limit.isTriggered())
                    turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            }
            else if(gamepad1.left_bumper)
            {
                turretMotor.setPower(0.2);
                if(limit.isTriggered())
                    turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            }
            else {
                turretMotor.setPower(0);
            }

            telemetry.addData("Turret Pos: ",turretMotor.getCurrentPosition());
            telemetry.addData("Current Degree: ", currentAngleDeg);
            telemetry.addData("Homed: ", limit.isTriggered());
            telemetry.update();
        }

    }
}
