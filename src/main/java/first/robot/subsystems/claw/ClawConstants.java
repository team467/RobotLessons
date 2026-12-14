package first.robot.subsystems.claw;

/** Constants for the claw. Positions are finger angles in radians (0 = fully closed). */
public class ClawConstants {
    /** Fully closed. */
    public static final double CLOSED_POSITION = 0.0;
    /** Wide enough to fit around the ball (the fingers touch the ball at about 0.64 rad). */
    public static final double OPEN_POSITION = 1.0;
    /** The fingers physically can't open past this (60 degrees). */
    public static final double MAX_POSITION = Math.toRadians(60.0);

    /** Voltage used when manually opening or closing the claw. */
    public static final double MANUAL_VOLTAGE = 4.0;

    public static final double kP = 12.0;
    public static final double kI = 0.0;
    public static final double kD = 0.2;
    public static final double POSITION_TOLERANCE = 0.02;
}
