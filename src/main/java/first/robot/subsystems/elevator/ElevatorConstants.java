package first.robot.subsystems.elevator;

/** Constants for the Elevator subsystem. */
public final class ElevatorConstants {

  /** Minimum lowered height of the elevator in meters. */
  public static final double MIN_HEIGHT = 0.30;

  /** Maximum raised height of the elevator in meters. */
  public static final double MAX_HEIGHT = 1.15;

  /** Voltage applied when manually raising or lowering the elevator. */
  public static final double MANUAL_VOLTAGE = 4.0;

  /** Voltage applied when holding the elevator stationary. */
  public static final double HOLD_VOLTAGE = 0.0;
}
