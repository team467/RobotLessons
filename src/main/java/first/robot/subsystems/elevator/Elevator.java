package first.robot.subsystems.elevator;

import static first.robot.subsystems.elevator.ElevatorConstants.*;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

/** The elevator raises and lowers the claw (the y-axis). */
@Logged
public class Elevator implements Mechanism {
  private final SparkMax motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
  private final RelativeEncoder encoder = motor.getEncoder();

  public Elevator() {
    setDefaultCommand(hold());
  }

  /** Returns the elevator position in meters. */
  public double getPosition() {
    Double pos = encoder.getPosition().get();
    // The encoder can return nothing before it has a reading, so fall back to the minimum.
    if (pos == null) {
      return MIN_POSITION;
    }
    return pos;
  }

  /** Manually raise the elevator until it reaches the maximum position. */
  public Command up() {
    return run(coroutine -> {
      while (getPosition() < MAX_POSITION) {
        motor.setVoltage(MANUAL_VOLTAGE);
        coroutine.yield();
      }
    }).named("Elevator Up");
  }

  /** Manually lower the elevator until it reaches the minimum position. */
  public Command down() {
    return run(coroutine -> {
      while (getPosition() > MIN_POSITION) {
        motor.setVoltage(-MANUAL_VOLTAGE);
        coroutine.yield();
      }
    }).named("Elevator Down");
  }

  /** Default command: stops the elevator motor when nothing else is running. */
  public Command hold() {
    return run(coroutine -> {
      motor.setVoltage(HOLD_VOLTAGE);
      coroutine.yield();
    }).named("Elevator Hold");
  }
}