package first.robot.subsystems.extender;

/** Constants for the Extender subsystem. */
public final class ExtenderConstants {

  /** Minimum retracted position of the extender in meters. */
  public static final double MIN_POSITION = 0.01;

  /** Maximum extended position of the extender in meters. */
  public static final double MAX_POSITION = 1.10;

  /** Voltage applied during manual extension and retraction. */
  public static final double MANUAL_VOLTAGE = 4.0;

  /** Voltage applied when holding the extender stationary. */
  public static final double HOLD_VOLTAGE = 0.0;

  /** Proportional gain for the extender PID controller. */
  public static final double KP = 20.0;

  /** Integral gain for the extender PID controller. */
  public static final double KI = 0.0;

  /** Derivative gain for the extender PID controller. */
  public static final double KD = 1.0;
}
