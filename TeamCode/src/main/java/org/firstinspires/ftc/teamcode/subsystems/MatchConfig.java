package org.firstinspires.ftc.teamcode.subsystems;

public final class MatchConfig {

    private MatchConfig() {}

    public enum Alliance {
        RED,
        BLUE
    }

    // CHANGE THESE BEFORE EACH MATCH
    public static final Alliance ALLIANCE = Alliance.RED;

    // AUTONOMOUS START
    public static final double AUTO_START_X = 56;
    public static final double AUTO_START_Y = 8;
    public static final double AUTO_START_HEADING = 180;

    // TELEOP START
    public static final double TELEOP_START_X = 7.75;
    public static final double TELEOP_START_Y = 120;
    public static final double TELEOP_START_HEADING = 90;
}