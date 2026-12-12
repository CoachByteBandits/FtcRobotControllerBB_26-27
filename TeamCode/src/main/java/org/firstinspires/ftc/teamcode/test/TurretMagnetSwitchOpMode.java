package org.firstinspires.ftc.teamcode.test;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.MagnetLimitSubsystem;

@TeleOp(name = "Turret Magnet Auto-Aim", group = "Test")
public class TurretMagnetSwitchOpMode extends LinearOpMode {

    // 1. Hardware constants — adjust to match your exact setup
    MagnetLimitSubsystem limit;
    static final double MOTOR_TICKS_PER_REV = 537.7; // 5203 312 RPM (13.7:1)
    static final double TURRET_GEAR_RATIO   = 2.75;  // goBILDA 2.75:1 Gear-Driven Turret
    static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;
    private double currTicks;

    // 2. Software rotation limits & tuning
    static final double MIN_ANGLE_DEG = -60.0;
    static final double MAX_ANGLE_DEG =  60.0;
    static final double MAX_POWER     =    0.1;
    static final double AIM_TOLERANCE =    1.0; // Deadband in degrees to prevent jitter
    static final int    PIPELINE_INDEX =   0;   // Your AprilTag or color pipeline index

    //Homing Variables
    // Positive power must turn the turret toward positive degrees (to the right, seen from above).
    // The switch trips at the EDGE of the magnet, not its center, so the turret may be a degree
    // or two off straight-ahead when it trips. Measure that and put it in HOME_ANGLE_DEG.
    static final double HOME_ANGLE_DEG  = 0.0;     // turret angle at the moment the switch trips; 0 = straight ahead
    static final double HOMING_POWER    = 0.2;    // creep speed while searching (always positive here)
    static final double SEARCH_DEG      = 30.0;    // how far to look each way from the starting position
    static final double HOMING_TIMEOUT  = 5.0;     // seconds before we give up
    static final boolean SWITCH_ACTIVE_LOW = false; // most magnetic switches read false at the magnet

    //Declaring hardware
    private DcMotor turretMotor;
    private Limelight3A limelight;

    private final ElapsedTime homingTimer = new ElapsedTime();
    private boolean homed = false;
    private double targetAngleDeg = 0.0;

    @Override
    public void runOpMode() {

        turretMotor = hardwareMap.get(DcMotor.class, "turret");
        limit = new MagnetLimitSubsystem(hardwareMap, "limit");

        // Initialize Limelight 3A (name must match your Robot Config)
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.start(); // Start polling frames
        telemetry.addLine("Limelight ready.");
        telemetry.update();

        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        //turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        telemetry.addData("Turret Pos: ",turretMotor.getCurrentPosition());
        telemetry.update();
        // ---------- 1. HOME AS SOON AS WE INITIALIZE ----------
        //Test Manual Homing
        homed = homeTurret();
        telemetry.addData("Turret", homed ? "HOMED" : "HOMING FAILED - point turret forward and re-init");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double currentAngleDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;

            /*if (!gamepad1.right_bumper) {
                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid()) {
                    double tx = result.getTx(); // Horizontal offset in degrees

                    // Only update target if outside deadband to avoid oscillation
                    if (Math.abs(tx) > AIM_TOLERANCE) {
                        // Flip "+ tx" to "- tx" if the turret turns away from the target
                        targetAngleDeg = currentAngleDeg - tx;
                    }
                }
                else{
                    targetAngleDeg = 0;
                    turretMotor.setPower(0.0);
                }
            } else {
                // Manual fallback controls when not auto-aiming
                if (gamepad1.a) {
                    targetAngleDeg = 0.0;
                } else if (gamepad1.x) {
                    targetAngleDeg = -90.0;
                } else if (gamepad1.b) {
                    targetAngleDeg = 90.0;
                }
            }*/

            // Clamp target angle to safe travel limits
            //targetAngleDeg = Range.clip(targetAngleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);

            // Command motor
            /*int targetTicks = (int) Math.round(targetAngleDeg * TICKS_PER_DEGREE);
            turretMotor.setTargetPosition(targetTicks);
            turretMotor.setPower(MAX_POWER);

            telemetry.addData("Auto-Aim Active", gamepad1.right_bumper);
            telemetry.addData("Target Ticks: ", targetTicks);
            telemetry.addData("Target Angle (deg)", "%.1f", targetAngleDeg);
            telemetry.addData("Current Angle (deg)", "%.1f", currentAngleDeg);
            telemetry.update();*/
        }

        limelight.stop(); // Stop polling when OpMode ends
    }

    /**
     * Find the magnet at the front and zero the encoder there.
     *
     * The magnet is in the middle of the turret's travel, so the turret could start on either
     * side of it. We look left first, then right, never more than SEARCH_DEG from the starting
     * position. Whichever way we found it, we finish the same way every time: step right until
     * the switch releases, then creep left until it trips. That way the encoder is always zeroed
     * at the same edge of the magnet.
     *
     * Returns false if the magnet was never found.
     */
    private boolean homeTurret() {
        // Zero the encoder where we are now, so we can measure how far the search has moved.
        homed = false;
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        homingTimer.reset();

        if (!atHome()) {
            boolean found = driveUntil(true, -HOMING_POWER);        // look left first
            if (!found) {
                found = driveUntil(true, HOMING_POWER);     // then look right
            }
            if (!found){
                return false;                               // do not guess where the turret is
            }
        }

        if (!driveUntil(false, HOMING_POWER)) return false;         // step right, just off the magnet
        sleep(1000);
        if (!driveUntil(true, -HOMING_POWER)) return false;         // creep left until the switch trips

        // This spot is HOME_ANGLE_DEG. Encoder zero now means "at the front".
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return true;
    }

    /**
     * Run the turret at the given power until atHome() equals wantAtHome.
     * Stops early if the turret has moved SEARCH_DEG from where homing started, or on timeout.
     * Returns true only if the switch ended in the wanted state.
     */
    private boolean driveUntil(boolean wantAtHome, double power) {
        while (!isStopRequested() && atHome() != wantAtHome) {
            double movedDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;   // since homing started
            boolean pastSweep = (power < 0 && movedDeg <= -SEARCH_DEG) || (power > 0 && movedDeg >=  SEARCH_DEG);
            telemetry.addData("Moved Deg: ",movedDeg);
            telemetry.addData("At Home: ",atHome());
            telemetry.addData("pastSweep: ",pastSweep);
            telemetry.update();

            if (pastSweep || homingTimer.seconds() > HOMING_TIMEOUT)
                break;

            //turretMotor.setPower(power);
            sleep(2000);
        }
        turretMotor.setPower(0);
        return atHome() == wantAtHome;
    }

    /** True when the magnet is in front of the switch. */
    private boolean atHome() {
        return SWITCH_ACTIVE_LOW !=limit.isTriggered();
    }

}
