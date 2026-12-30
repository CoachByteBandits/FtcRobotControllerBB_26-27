package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

/**
 * The whole robot in one object. Every OpMode starts with this one line:
 *
 *   Robot robot = new Robot(hardwareMap);                                    // default alliance
 *   Robot robot = new Robot(hardwareMap, ByteBanditsConstants.RED_ALLIANCE); // or choose one
 *
 * and then uses the parts it needs:
 *
 *   robot.drive.driveWithGamepad(gamepad1);
 *   robot.turret.home(this);
 *   robot.shooter.setTargetVelocity(1200);
 *   robot.update();   // once every loop: reads the Pinpoint and color sensors
 *
 * Adding a new subsystem, or renaming something in the robot configuration, is now a change
 * in one place instead of in every OpMode.
 *
 * Keep the robot still while this is being created (the Pinpoint is settling).
 */
public class Robot {

    public final DrivetrainSubsystem drive;
    public final TurretSubsystem turret;
    public final LimelightSubsystem vision;
    public final ShooterSubsystem shooter;
    public final FeederSubsystem feeder;
    public final IntakeSubsystem intake;
    public final FlowerSubsystem flower;
    public final RgbIndicator rgbFW;
    public final RgbIndicator rgbCam;
    public final ColorSensorSubsystem colorSensors;
    public final PinpointSubsystem pinpoint;

    /** Which alliance's AprilTags the turret aims at: ByteBanditsConstants.RED_ALLIANCE or BLUE_ALLIANCE. */
    public final char alliance;

    public Robot(HardwareMap hardwareMap) {
        this(hardwareMap, ByteBanditsConstants.DEFAULT_ALLIANCE);
    }

    public Robot(HardwareMap hardwareMap, char alliance) {
        this.alliance = alliance;

        drive   = new DrivetrainSubsystem(hardwareMap);
        vision  = new LimelightSubsystem(hardwareMap, LIMELIGHT);
        shooter = new ShooterSubsystem(hardwareMap);
        feeder  = new FeederSubsystem(hardwareMap);
        intake  = new IntakeSubsystem(hardwareMap);
        flower  = new FlowerSubsystem(hardwareMap);
        rgbFW     = new RgbIndicator(hardwareMap);
        rgbCam     = new RgbIndicator(hardwareMap);
        turret  = new TurretSubsystem(hardwareMap, TURRETSPIN, TURRETFRONTLIMIT,TURRETREARLIMIT);
        colorSensors = new ColorSensorSubsystem(hardwareMap);
        pinpoint     = new PinpointSubsystem(hardwareMap);

        if(alliance == RED_ALLIANCE)
            vision.setPipeline(RED_PIPELINE);
        else
            vision.setPipeline(BLUE_PIPELINE);

        vision.start();
    }

    public void update() {
        pinpoint.update();
        colorSensors.update();
        rgbCam.showPollenStatus(
                colorSensors.shooterSeesPollen(),
                colorSensors.intakeSeesPollen()
        );
    }


    /**
     * One step of auto-aim: read the Limelight and turn the turret toward our alliance's tag.
     * Call every loop while aiming. Returns true if the tag was visible this loop.
     *
     * TeleOp and autonomous both use this, so they always aim the same way.
     */
    public boolean autoAimTurret() {
        // If using an IMU/Odometry heading, pass it here for MegaTag2:
        // double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        // vision.updateWithOrientation(headingDeg, 0);

        vision.update();
        boolean hasTarget = vision.hasValidTarget() && vision.hasMyAllianceTags(alliance);
        double tx = hasTarget ? vision.getTx() : 0.0;   // horizontal offset in degrees
        turret.autoAim(hasTarget, tx);
        return hasTarget;
    }

    /** True when the turret is on the tag AND the flywheel is at speed. */
    public boolean isReadyToShoot() {
        return turret.isOnTarget() && shooter.isAtTarget();
    }

    /** Stop everything. Call at the end of every OpMode. */
    public void stop() {
        drive.stop();
        turret.stop();
        shooter.stop();
        intake.stop();
        flower.stop();
        feeder.retract();
        vision.stop();
    }
}