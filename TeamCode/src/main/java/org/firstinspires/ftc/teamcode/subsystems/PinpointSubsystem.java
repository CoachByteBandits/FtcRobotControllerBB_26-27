package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static org.firstinspires.ftc.teamcode.subsystems.ByteBanditsConstants.*;

/**
 * The goBILDA Pinpoint odometry computer: where the robot is on the field.
 *
 *   pinpoint.update();                       // once every loop, BEFORE reading
 *   pinpoint.getX();    pinpoint.getY();     // inches, Pedro coordinates
 *   pinpoint.getHeadingDeg();                // degrees, -180 to 180, + is to the left
 *
 * Pod offsets, pod type, directions and the configuration name come from
 * pedro/Constants (localizerConfig).
 *
 * Keep the robot still while this is being created.
 */
public class PinpointSubsystem {

    private static final long IMU_SETTLE_MS = 500;

    private final PinpointLocalizer localizer;

    public PinpointSubsystem(HardwareMap hardwareMap) {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        waitForImu();
        resetToStart();
    }

    /** Read the newest position from the Pinpoint. Call once every loop. */
    public void update() {
        localizer.update();
    }

    /** Put the robot back at the starting pose from ByteBanditsConstants. */
    public void resetToStart() {
        setPose(START_X, START_Y, START_HEADING_DEG);
    }

    /** Tell the Pinpoint where the robot is (inches, inches, degrees). */
    public void setPose(double x, double y, double headingDeg) {
        localizer.setPose(new Pose(x, y, Math.toRadians(headingDeg)));
    }

    /** The full Pedro pose (inches and radians). */
    public Pose getPose() {
        return localizer.pose();
    }

    public double getX() {
        return getPose().x();
    }

    public double getY() {
        return getPose().y();
    }

    /** Heading in degrees, wrapped to -180..180. */
    public double getHeadingDeg() {
        return AngleUnit.normalizeDegrees(Math.toDegrees(getPose().heading()));
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f", getX(), getY(), getHeadingDeg());
    }

    private void waitForImu() {
        try {
            Thread.sleep(IMU_SETTLE_MS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();   // let the OpMode still see the stop request
        }
    }
}