package org.firstinspires.ftc.teamcode.test;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;

@TeleOp(name = "TeleOp Turret Flywheel Test", group = "Test")

public class TurretTeleOpTest extends LinearOpMode{

    // 1. Hardware constants
    static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;
    private double curr_velocity;
    static final double VELOCITY_TOLERANCE = 15.0;


    // 2. Software rotation limits & tuning
    static final double MIN_ANGLE_DEG = -90.0;
    static final double MAX_ANGLE_DEG =  90.0;
    static final double MANUAL_POWER   =   0.25; // Speed for X/A/B preset moves
    static final double AIM_TOLERANCE =    1.0; // Deadband in degrees to prevent jitter
    static final double KP_AIM         =   0.015;// Proportional gain for Limelight tracking (tune as needed)- The offset between Limelight and turret
    static final double MIN_AIM_POWER  =   0.06; // Minimum power to overcome turret friction
    static final double MAX_AIM_POWER  =   0.30; // Max auto-aim speed

    // 3. Homing Variables
    // Positive power must turn the turret toward positive degrees (to the right, seen from above).
    // The switch trips at the EDGE of the magnet, not its center, so the turret may be a degree
    // or two off straight-ahead when it trips. Measure that and put it in HOME_ANGLE_DEG.
    static final double HOME_ANGLE_DEG  = -2.0;     // turret angle at the moment the switch trips; 0 = straight ahead
    static final double HOMING_POWER    = 0.25;    // creep speed while searching (always positive here)
    static final double SEARCH_DEG      = 90.0;    // how far to look each way from the starting position
    static final double HOMING_TIMEOUT  = 3.0;     // seconds before we give up

    // 4. Declaring hardware
    private DcMotorEx turretMotor;
    private DcMotorEx turretFW;
    private DcMotorEx turretIntake;
    private MagnetLimitSubsystem limit;
    private LimelightSubsystem vision;


    //5. Alliance Team Colors
    private static final char RED_ALLIANCE = 'R';
    private static final char BLUE_ALLIANCE = 'B';

    private boolean homed = false;
    private double targetAngleDeg = 0.0;

    @Override
    public void runOpMode(){
        //1. Initialize Hardware
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretFW = hardwareMap.get(DcMotorEx.class, "turretFlywheel");
        turretIntake = hardwareMap.get(DcMotorEx.class, "turretIntake");
        limit = new MagnetLimitSubsystem(hardwareMap, "limit");
        vision = new LimelightSubsystem(hardwareMap, "limelight");



        turretMotor.setDirection(DcMotorEx.Direction.FORWARD);
        turretFW.setDirection(DcMotorEx.Direction.REVERSE);
        turretFW.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        turretFW.setVelocityPIDFCoefficients(1.5,0.0, 0.0, 11.7);

        turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        vision.start();

        telemetry.addLine("Ready- Press start to home turret.");
        telemetry.update();

        waitForStart();

        // Home Turret
        homed = homeTurret();

        // Hold initial home position
        targetAngleDeg = HOME_ANGLE_DEG;
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(MANUAL_POWER);

        curr_velocity = 1500.0;
        turretFW.setVelocity(curr_velocity);

        while (opModeIsActive()) {
            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
            double tx = 0.0;
            boolean hasTarget = false;

            // Hold Right Bumper to auto-track with Limelight

            if (gamepad1.right_bumper) {
                // AUTO-AIM MODE: Use direct proportional velocity control so turret tracks smoothly both left and right
                if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }

                // If using an IMU/Odometry heading, pass it here for MegaTag2:
                // double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                // vision.updateWithOrientation(headingDeg, 0);

                vision.update();

                double aimPower = 0.0;

                if (vision.hasValidTarget() && vision.hasMyAllianceTags(BLUE_ALLIANCE)) {
                    hasTarget = true;
                    tx = vision.getTx(); // Horizontal offset in degrees

                    if (Math.abs(tx) > AIM_TOLERANCE) {
                        // Positive tx -> positive power (turn right)
                        // Negative tx -> negative power (turn left)
                        // Flip signs below ONLY if turret rotates away from the tag
                        aimPower = (-tx * KP_AIM) + (Math.signum(-tx) * MIN_AIM_POWER);
                        aimPower = Range.clip(aimPower, -MAX_AIM_POWER, MAX_AIM_POWER);
                    }

                }

                // Enforce software rotation limits so cables never wrap
                if ((currentAngleDeg >= MAX_ANGLE_DEG && aimPower > 0) || (currentAngleDeg <= MIN_ANGLE_DEG && aimPower < 0)) {
                    aimPower = 0.0;
                }
                turretMotor.setPower(aimPower);
            } else {

                // MANUAL PRESET MODE: Use RUN_TO_POSITION to hold angle
                if (turretMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                    int holdTicks = (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
                    turretMotor.setTargetPosition(holdTicks);
                    turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                }
                // Manual fallback controls when not auto-aiming
                if (gamepad1.a) {
                    targetAngleDeg = 0.0;
                } else if (gamepad1.x) {
                    targetAngleDeg = -5.0;
                } else if (gamepad1.b) {
                    targetAngleDeg = 5.0;
                }

                // Command motor
                targetAngleDeg = Range.clip(targetAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
                int targetTicks = (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
                turretMotor.setTargetPosition(targetTicks);
                turretMotor.setPower(MANUAL_POWER);
            }

            if (gamepad1.y){
                turretIntake.setPower(-0.25);
                sleep(100);
                turretIntake.setPower(0.0);
            }
            /**if (gamepad1.right_trigger>0.0){
             curr_velocity += gamepad1.right_trigger;
             }
             if (gamepad1.left_trigger>0.0){
             curr_velocity -= gamepad1.left_trigger;
             }
             turretFW.setVelocity(curr_velocity);*/
            if (gamepad1.right_trigger > 0.0) {
                turretFW.setVelocity(curr_velocity);
            }


            telemetry.addData("Homed", homed);
            telemetry.addData("Magnet Triggered", limit.isTriggered());
            telemetry.addData("Auto-Aim Active", gamepad1.right_bumper);
            telemetry.addData("Target Visible", hasTarget);
            telemetry.addData("tx (deg)", "%.2f", tx);
            telemetry.addData("Target Angle (deg)", "%.1f", targetAngleDeg);
            telemetry.addData("Current Angle (deg)", "%.1f", currentAngleDeg);
            telemetry.addData("Flywheel Velocity", turretFW.getVelocity());
            telemetry.update();
        }
        vision.stop(); // Stop polling when OpMode ends

    }

    private boolean homeTurret(){
        if (isMagnetDetected()){
            zeroTurretEncoder();
            return true;
        }
        ElapsedTime timeout = new ElapsedTime();
        int maxSearchTicks = (int) (SEARCH_DEG*TICKS_PER_DEGREE);

        //Phase 1- Sweeping right
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setPower(HOMING_POWER);
        while (opModeIsActive() && !isMagnetDetected()){
            if (Math.abs(turretMotor.getCurrentPosition()) >= maxSearchTicks || timeout.seconds()>HOMING_TIMEOUT){
                break;  //Sweeping right did not find magnet, now sweeping left
            }
            telemetry.addLine("Homing right...");
            telemetry.addData("Current Pos", turretMotor.getCurrentPosition());
            telemetry.update();
        }
        if (isMagnetDetected()){
            turretMotor.setPower(0);
            sleep(50);
            zeroTurretEncoder();
            return true;
        }

        // Phase 2: Sweep left (negative ticks)
        timeout.reset();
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
            telemetry.update();
        }
        turretMotor.setPower(0);
        sleep(50);

        if (isMagnetDetected()) {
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

