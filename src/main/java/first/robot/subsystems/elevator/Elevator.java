package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;

import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

import static first.robot.subsystems.elevator.ElevatorConstants.*;

/** The elevator moves the body up and down (the y-axis). */
@Logged
public class Elevator implements Mechanism {

  private final SparkMax motor;
  private final RelativeEncoder encoder;

  public Elevator() {
    
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_SPARK_MAX_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold()); 
  }

  /**
   * Manually move the elevator up until it reaches the maximum height.
   *
   * @return a command that raises the elevator
   */
  public Command up() {
    return run(coroutine -> {
      // Stop before reaching the top physical limit
      while (encoder.getPosition().get() < MAX_HEIGHT) {
        motor.setVoltage(MANUAL_VOLTAGE);
        coroutine.yield();
      }
      motor.setVoltage(HOLD_VOLTAGE);
    }).named("Elevator Up");
  }

  /**
   * Manually move the elevator down until it reaches the minimum height.
   *
   * @return a command that lowers the elevator
   */
  public Command down() {
    return run(coroutine -> {
      // Stop before reaching the bottom physical limit
      while (encoder.getPosition().get() > MIN_HEIGHT) {
        motor.setVoltage(-MANUAL_VOLTAGE);
        coroutine.yield();
      }
      motor.setVoltage(HOLD_VOLTAGE);
    }).named("Elevator Down");
  }

  /**
   * Hold the elevator in place by applying zero voltage.
   *
   * @return a command that stops the elevator from moving
   */
  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).named("Elevator Hold");
  }
}
