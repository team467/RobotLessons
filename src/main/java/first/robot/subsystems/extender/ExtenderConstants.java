package first.robot.subsystems.extender;

/**
 * Constants for the extender subsystem.
 */
public final class ExtenderConstants {

    private ExtenderConstants() {}

    // Extender positions
    public static final double EXTENDED_POSITION = 1.10;
    public static final double RETRACTED_POSITION = 0.01;

    // Motor voltages
    public static final double EXTEND_VOLTAGE = 12.0;
    public static final double RETRACT_VOLTAGE = -12.0;
    public static final double STOP_VOLTAGE = 0.0;
}