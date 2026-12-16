package first.robot.subsystems.elevator;

public class ElevatorConstants {
    public static final double MIN_POSITION = 0.25;
    public static final double MAX_POSITION = 1.20;
    public static final double MANUAL_VOLTAGE = 6.0;

    public static final double kP = 18.0;
    public static final double kI = 0.0;
    public static final double kD = 1.0;
    public static final double POSITION_TOLERANCE = 0.01;

    /** Voltage needed to hold the carriage up against gravity. */
    public static final double kG = 0.7;
}