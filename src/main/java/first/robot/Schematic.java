package first.robot;

/** Electrical schematic constants (CAN IDs and hardware port assignments) for the robot. */
public final class Schematic {



  private Schematic() {}

  // ---- USB Ports ----
  public static final int DRIVER_CONTROLLER_PORT = 1;
  public static final int CLAW_BALL_SENSOR_PORT = 2;
  public static final int CLAW_BALL_SENSOR_DIO = 1;

  // ---- Motor Controller CAN IDs ----
  public static final int DRIVE_CAN_ID = 1;
  public static final int EXTENDER_CAN_ID = 3;
  public static final int ELEVATOR_CAN_ID = 2;
  public static final int CLAW_CAN_ID = 4;
  public static final Double ELEVATOR_MIN_POSITION = 0.0;
  public static final Double ELEVATOR_MAX_POSITION = 1.20;
}
