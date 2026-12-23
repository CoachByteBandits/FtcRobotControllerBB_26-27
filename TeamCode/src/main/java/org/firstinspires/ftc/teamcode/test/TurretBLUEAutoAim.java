package org.firstinspires.ftc.teamcode.test;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;

@TeleOp(name = "Autoaim BLUE", group = "Test")

public class TurretBLUEAutoAim extends LinearOpMode{

    // 1. Hardware constants
    static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;
    static final double VELOCITY_TOLERANCE = 15.0;

    static final double CAMERA_HEIGHT = 18.5;
    static final double TAG_HEIGHT = 49.0;
    static final double DELTA_HEIGHT = TAG_HEIGHT - CAMERA_HEIGHT;
    static final double PITCH = 30.0; //Camera Mount Angle
    static final double CAM_FWD = 7.5;
    static final double TARGET_HEIGHT = TAG_HEIGHT + 12.0; // ~61.0 in (12 in above the tag)
    static final double LAUNCHER_HEIGHT = 13.0;           // Measure from floor to launcher exit



    // 2. Turret Software rotation limits & tuning
    static final double MIN_ANGLE_DEG = -90.0;
    static final double MAX_ANGLE_DEG =  90.0;
    static final double MANUAL_POWER   =   0.25; // Speed for X/A/B preset moves
    static final double AIM_TOLERANCE =    5.0; // Deadband in degrees to prevent jitter
    static final double KP_AIM         =   0.015;// Proportional gain for Limelight tracking (tune as needed)- The offset between Limelight and turret
    static final double MIN_AIM_POWER  =   0.06; // Minimum power to overcome turret friction
    static final double MAX_AIM_POWER  =   0.40; // Max auto-aim speed


    // 3. Homing Variables
    // Positive power must turn the turret toward positive degrees (to the right, seen from above).
    // The switch trips at the EDGE of the magnet, not its center, so the turret may be a degree
    // or two off straight-ahead when it trips. Measure that and put it in HOME_ANGLE_DEG.
    static final double HOME_ANGLE_DEG  = -2.0;     // turret angle at the moment the switch trips; 0 = straight ahead
    static final double HOMING_POWER    = 0.35;    // creep speed while searching (always positive here)
    static final double SEARCH_DEG      = 90.0;    // how far to look each way from the starting position
    static final double HOMING_TIMEOUT  = 3.0;     // seconds before we give up

    // 4. Declaring hardware
    private DcMotorEx turretMotor;
    private DcMotorEx turretFW;
    private DcMotorEx turretTrans;

    private MagnetLimitSubsystem limit;
    private LimelightSubsystem vision;

    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;

    private GoBildaPinpointDriver pinpoint;


    //5. Alliance Team Colors
    private static final char RED_ALLIANCE = 'R';
    private static final char BLUE_ALLIANCE = 'B';
    private static final int ALLIANCE_PIPELINE = 8; // 7 Red Tags & 8 for Blue Tags

    //6. OpMode Variables
    private boolean homed = false;
    private double targetAngleDeg = 0.0;
    private double curr_velocity;
    private double txOffset = 5.0;

    @Override
    public void runOpMode(){
        //1. Initialize Hardware
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretFW = hardwareMap.get(DcMotorEx.class, "turretFW");
        turretTrans = hardwareMap.get(DcMotorEx.class, "turretTrans");

        limit = new MagnetLimitSubsystem(hardwareMap, "limit");
        vision = new LimelightSubsystem(hardwareMap, "limelight");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        leftFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.FORWARD);
        rightFront.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.REVERSE);

        turretMotor.setDirection(DcMotorEx.Direction.FORWARD);
        turretFW.setDirection(DcMotorEx.Direction.FORWARD);
        turretFW.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        turretTrans.setDirection(DcMotorEx.Direction.REVERSE);
        turretTrans.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        pinpoint.setOffsets(-84.0, -44.45, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        //turretFW.setVelocityPIDFCoefficients(1.5,0.0, 0.0, 11.7);

        turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        vision.setPipeline(ALLIANCE_PIPELINE);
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

        // Set initial Flywheel velocity
        curr_velocity = 0.00;
        turretFW.setVelocity(curr_velocity);

        while (opModeIsActive()) {
            pinpoint.update();
            //1. Driving the robot around

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double frontLeftPower = -(y + x + rx);
            double backLeftPower = -(y - x + rx);
            double frontRightPower = -(y - x - rx);
            double backRightPower = -(y + x - rx);

            frontLeftPower = Range.clip(frontLeftPower, -1.0, 1.0);
            backLeftPower = Range.clip(backLeftPower, -1.0, 1.0);
            frontRightPower = Range.clip(frontRightPower, -1.0, 1.0);
            backRightPower = Range.clip(backRightPower, -1.0, 1.0);

            leftFront.setPower(frontLeftPower);
            leftBack.setPower(backLeftPower);
            rightFront.setPower(frontRightPower);
            rightBack.setPower(backRightPower);

            //2. Limelight Aiming at AprilTag
            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
            double tx = 0.0;
            double ty = 0.0;
            double fwd = 0.0;
            double xTag = CAM_FWD + fwd;
            double aimPower = 0.0;
            boolean hasTarget = false;
            double turnDeg = Math.toDegrees(Math.atan2(y, x)); // + = left
            double range = Math.hypot(x, y);
            double rise = TARGET_HEIGHT - LAUNCHER_HEIGHT;


            // Hold Right Bumper to auto-track with Limelight

            if (!gamepad1.right_bumper) {
                // AUTO-AIM MODE: Use direct proportional velocity control so turret tracks smoothly both left and right
                if (turretMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }

                // If using an IMU/Odometry heading, pass it here for MegaTag2:
                // double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                // vision.updateWithOrientation(headingDeg, 0);

                vision.update();

                if (vision.hasValidTarget() && vision.hasMyAllianceTags(BLUE_ALLIANCE)) {
                    hasTarget = true;
                    tx = vision.getTx(); // Horizontal offset in degrees
                    ty = vision.getTy();

                    //Check if target is left of limelight and add/subtract offset to improve shooting accuracy
                    /**if(tx<0){
                     tx += txOffset;
                     }*/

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
                    targetAngleDeg = -30.0;
                } else if (gamepad1.b) {
                    targetAngleDeg = 30.0;
                }

                // Command motor
                targetAngleDeg = Range.clip(targetAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
                int targetTicks = (int) Math.round((targetAngleDeg - HOME_ANGLE_DEG) * TICKS_PER_DEGREE);
                turretMotor.setTargetPosition(targetTicks);
                turretMotor.setPower(MANUAL_POWER);
            }

            /*if (gamepad1.y){
                turretIntake.setPower(-0.25);
                sleep(100);
                turretIntake.setPower(0.0);
            }*/


            //Get ty from Camera and calculate horizontal distance to bottom of tag
            if (hasTarget) {
                fwd = DELTA_HEIGHT / Math.tan(Math.toRadians(PITCH + ty));
            }

            if(50< fwd && fwd <=70){
                curr_velocity = 1100;
            } else if (fwd > 70 && fwd<=90) {
                curr_velocity = 1110;
            } else if (fwd > 90 && fwd <= 110) {
                curr_velocity = 1120;
            } else if (fwd >110 && fwd <= 140){
                curr_velocity = 1130;
            }


            // Manual adjust the flywheel speed
            if (gamepad1.right_trigger>0.0){
                curr_velocity += 5;
            }
            else if (gamepad1.left_trigger>0.0){
                curr_velocity -= 5;
            }

            // Set Flywheel velocity
            turretFW.setVelocity(curr_velocity);
            turretTrans.setVelocity(curr_velocity);

            //Print Telemetry
            telemetry.addData("Homed", homed);
            telemetry.addData("Magnet Triggered", limit.isTriggered());
            telemetry.addData("Auto-Aim Active", !gamepad1.right_bumper);
            telemetry.addData("Target Visible", hasTarget);
            telemetry.addData("tx (deg)", "%.2f", tx);
            telemetry.addData("ty (deg)", "%.2f", ty);
            telemetry.addData("Target Angle (deg)", "%.1f", targetAngleDeg);
            telemetry.addData("Current Angle (deg)", "%.1f", currentAngleDeg);
            telemetry.addData("Flywheel Velocity", turretFW.getVelocity());
            telemetry.addData("FWD", fwd);

            // Pinpoint Odometry Telemetry
            Pose2D pos = pinpoint.getPosition();
            telemetry.addData("X (in)", pos.getX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", pos.getY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", pos.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Status", pinpoint.getDeviceStatus());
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

//BLUE AUTOAIM