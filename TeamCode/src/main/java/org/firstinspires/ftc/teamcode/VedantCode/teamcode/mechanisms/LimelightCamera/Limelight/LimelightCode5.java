/*package org.firstinspires.ftc.teamcode.Limelight;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class LimelightCode5 extends LinearOpMode {
    private DcMotorEx leftMotor = null;
    private DcMotorEx rightMotor = null;
    private Limelight3A limelight = null;
    private CRServo rightFlywheel = null;
    // Measure these on YOUR robot and field (inches, degrees)
    //Pitch = Park at a tape-measured distance, read ty, then solve pitch = atan(Δh ÷ F) − ty
    static final double CAM_HEIGHT = 11.5, CAM_PITCH = 10.0;
    static final double CAM_FWD = -6.5, CAM_LEFT = 0.0;   // lens from launcher
    static final double TAG_HEIGHT = 50;
    static final double TGT_BEHIND = 7.5, TGT_RIGHT = 0.0; // target from tag

    LLResult r = limelight.getLatestResult();

    //height from floor to center of tag cluster is ~50 inches



    @Override
    public void runOpMode() {

        leftMotor = hardwareMap.get(DcMotorEx.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotorEx.class, "rightMotor");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        rightFlywheel = hardwareMap.get(CRServo.class, "rightFlywheel");

        leftMotor.setDirection(FORWARD);
        rightMotor.setDirection(FORWARD);
        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addData("Status", "Initialized - camera + flywheel test");
        telemetry.update();



        while (opModeIsActive()) {
            double drive = -gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;

            double leftPower = drive + turn;
            double rightPower = drive - turn;

            double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));
            if (max > 1.0) {
                leftPower /= max;
                rightPower /= max;
            }

            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);


            if (gamepad1.a) {
                rightFlywheel.setPower(1.5);
            }
            if (gamepad1.b){
                rightFlywheel.setPower(0.0);
            }

            r=limelight.getLatestResult();


            if (r != null && r.isValid()){
                telemetry.addData("Tx: ", r.getTx());
                telemetry.addData("Ty: ", r.getTy());

                //STEP 1
                double tx = Math.toRadians(r.getTx());
                double ty = Math.toRadians(r.getTy());
                double pitch = Math.toRadians(CAM_PITCH);

                //STEP 2  Finds distance, angle, and side from Camera -> Target
                double dh   = TAG_HEIGHT - CAM_HEIGHT;
                double fwd  = dh / Math.tan(pitch + ty);
                double side = fwd * Math.tan(tx) * Math.cos(ty) / Math.cos(pitch + ty);

                //STEP 3  Finds robot offset
                double xTag = CAM_FWD + fwd;
                double yTag = CAM_LEFT - side;

                // Step 4 Tag to Target Offset
                //double psi = Math.toRadians(wallDirectionDeg - headingDeg);
                //double x = xTag + TGT_BEHIND * Math.cos(psi) + TGT_RIGHT  * Math.sin(psi);
                //double y = yTag + TGT_BEHIND * Math.sin(psi) - TGT_RIGHT  * Math.cos(psi);


                // Step 5 Aim
                //double turnDeg = Math.toDegrees(Math.atan2(y, x)); // + = left
                //double range   = Math.hypot(x, y);




            }


        }




    }
}
*/
package org.firstinspires.ftc.teamcode.VedantCode.teamcode.mechanisms.LimelightCamera.Limelight;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class LimelightCode5 extends LinearOpMode {

    // Hardware
    private DcMotorEx leftMotor;
    private DcMotorEx rightMotor;
    private Limelight3A limelight;
    private CRServo rightFlywheel;
    private LLResult r;

    // Camera measurements
    static final double CAM_HEIGHT = 11.5;
    static final double CAM_PITCH = 10.0;

    // Camera position relative to launcher
    static final double CAM_FWD = -6.5;
    static final double CAM_LEFT = 0.0;

    // Tag measurements
    static final double TAG_HEIGHT = 50.0;

    @Override
    public void runOpMode() {

        leftMotor = hardwareMap.get(DcMotorEx.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotorEx.class, "rightMotor");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        rightFlywheel = hardwareMap.get(CRServo.class, "rightFlywheel");

        leftMotor.setDirection(FORWARD);
        rightMotor.setDirection(FORWARD);

        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {

            // Driving
            double drive = -gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;

            double leftPower = drive + turn;
            double rightPower = drive - turn;

            double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));

            if (max > 1.0) {
                leftPower /= max;
                rightPower /= max;
            }

            leftMotor.setPower(leftPower);
            rightMotor.setPower(rightPower);

            // Flywheel test
            if (gamepad1.a) {
                rightFlywheel.setPower(1.0);
            }

            if (gamepad1.b) {
                rightFlywheel.setPower(0.0);
            }

            // Limelight
            r = limelight.getLatestResult();

            if (r != null && r.isValid()) {

                telemetry.addData("Tx", r.getTx());
                telemetry.addData("Ty", r.getTy());

                // Step 1
                double tx = Math.toRadians(r.getTx());
                double ty = Math.toRadians(r.getTy());
                double pitch = Math.toRadians(CAM_PITCH);

                // Step 2
                double dh = TAG_HEIGHT - CAM_HEIGHT;
                double fwd = dh / Math.tan(pitch + ty);
                double side = fwd * Math.tan(tx) * Math.cos(ty) / Math.cos(pitch + ty);

                // Step 3
                double xTag = CAM_FWD + fwd;
                double yTag = CAM_LEFT - side;

                // Step 4
                double turnDeg = Math.toDegrees(Math.atan2(yTag, xTag));
                double range = Math.hypot(xTag, yTag);
                telemetry.addData("Forward Distance", fwd);
                telemetry.addData("Side Distance", side);
                telemetry.addData("Target X", xTag);
                telemetry.addData("Target Y", yTag);
                telemetry.addData("Turn Degrees", turnDeg);
                telemetry.addData("Range", range);

            } else {
                telemetry.addLine("No AprilTag Visible");
            }

            telemetry.update();
        }

        limelight.stop();
    }
}