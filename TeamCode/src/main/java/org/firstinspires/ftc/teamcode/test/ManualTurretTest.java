package org.firstinspires.ftc.teamcode.test;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;

@TeleOp(name = "Turret Manuel Test", group = "Test")

public class ManualTurretTest extends LinearOpMode{

    // 1. Hardware constants
    static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    // 2. Software rotation limits & tuning
    static final double MIN_ANGLE_DEG = -90.0;
    static final double MAX_ANGLE_DEG =  90.0;
    static final double MAX_POWER     =    0.1;
    static final double AIM_TOLERANCE =    1.0; // Deadband in degrees to prevent jitter
    static final int    PIPELINE_INDEX =   0;   // Your AprilTag or color pipeline index

    // 3. Homing Variables
    // Positive power must turn the turret toward positive degrees (to the right, seen from above).
    // The switch trips at the EDGE of the magnet, not its center, so the turret may be a degree
    // or two off straight-ahead when it trips. Measure that and put it in HOME_ANGLE_DEG.
    static final double HOME_ANGLE_DEG  = 0.0;     // turret angle at the moment the switch trips; 0 = straight ahead
    static final double HOMING_POWER    = 0.25;    // creep speed while searching (always positive here)
    static final double SEARCH_DEG      = 90.0;    // how far to look each way from the starting position
    static final double HOMING_TIMEOUT  = 5.0;     // seconds before we give up

    // 4. Declaring hardware
    private DcMotor turretMotor;
    MagnetLimitSubsystem limit;

    private boolean homed = false;
    private double targetAngleDeg = 0.0;

    @Override
    public void runOpMode(){
        //1. Initialize Hardware
        turretMotor = hardwareMap.get(DcMotor.class, "turret");
        limit = new MagnetLimitSubsystem(hardwareMap, "limit");

        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addLine("Ready- Press start to home turret.");
        telemetry.update();

        waitForStart();
        homed = homeTurret();
        while (opModeIsActive()){
            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
            telemetry.addData("Homed- ", homed);
            telemetry.addData("Turret Pos: ",turretMotor.getCurrentPosition());
            telemetry.addData("Current Degree: ", currentAngleDeg);
            telemetry.update();
        }

    }

    private boolean homeTurret(){
        if (isMagnetDetected()){
            zeroTurretEncoder();
            return true;
        }
        ElapsedTime timeout = new ElapsedTime();
        int maxSearchTicks = (int) (SEARCH_DEG*TICKS_PER_DEGREE);

        turretMotor.setPower(HOMING_POWER);
        while (opModeIsActive() && !isMagnetDetected()){
            if (Math.abs(turretMotor.getCurrentPosition()) >= maxSearchTicks || timeout.seconds()>HOMING_TIMEOUT){
                break;  //Sweeping right did not find magnet, now sweeping left
            }
            telemetry.addLine("Homing right...");
            telemetry.addData("Current Pos", turretMotor.getCurrentPosition());
            telemetry.addData("Max Ticks", maxSearchTicks);
            telemetry.update();
        }
        if (isMagnetDetected()){
            turretMotor.setPower(0);
            sleep(50);
            zeroTurretEncoder();
            return true;
        }
        turretMotor.setPower(-HOMING_POWER);
        while (opModeIsActive() && !isMagnetDetected()){
            if (Math.abs(turretMotor.getCurrentPosition()) <= -maxSearchTicks || timeout.seconds()>HOMING_TIMEOUT){
                turretMotor.setPower(0);
                telemetry.addLine("HOMING FAILED");
                telemetry.update();
                return false;
            }
            telemetry.addLine("Homing left...");
            telemetry.addData("Current Pos", turretMotor.getCurrentPosition());
            telemetry.addData("Max Ticks", maxSearchTicks);
            telemetry.update();
        }
        turretMotor.setPower(0);
        sleep(50);

        if (isMagnetDetected()){
            turretMotor.setPower(0);
            sleep(50);
            zeroTurretEncoder();
            return true;
        }
        return false;
    }

    private boolean isMagnetDetected(){
        telemetry.addData("isMagnetDetected: ", limit.isTriggered());
        telemetry.update();
        return limit.isTriggered();
    }

    private void zeroTurretEncoder(){
        turretMotor.setPower(0);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}

