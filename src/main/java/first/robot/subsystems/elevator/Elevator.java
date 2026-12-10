package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.RelativeEncoder;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

import static first.robot.subsystems.elevator.ElevatorConstants.MAXIMUM_ELEVATION;
import static first.robot.subsystems.elevator.ElevatorConstants.MINIMUM_ELEVATOR;
import static first.robot.subsystems.elevator.ElevatorConstants.LEVEL_VOLTAGE;
import static first.robot.subsystems.elevator.ElevatorConstants.UP_VOLTAGE;
import static first.robot.subsystems.elevator.ElevatorConstants.DOWN_VOLTAGE;
import org.wpilib.math.controller.PIDController;

public class Elevator implements Mechanism {
 private final SparkMax motor;
 private RelativeEncoder encoder;
 private final PIDController pid = new PIDController(30,0,1);

  public Elevator() {
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(level());
  }

  public Command moveToSetpoint(double setpoint) {
  return run(coroutine -> {
    pid.reset();
    pid.setSetpoint(setpoint);
      while (Math.abs(encoder.getPosition().get() - setpoint)>0.1) {
        double currentPosition = encoder.getPosition().get();
    double newVoltage = pid.calculate(currentPosition);
          motor.setVoltage(newVoltage);
        coroutine.yield();
      }
    }).named("Elevator to Setpoint");
}
/**
 * holds elevator level
 * @return
 */
  public Command level () {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(LEVEL_VOLTAGE);
        coroutine.yield();
      }
    }).named("Elevator Level");
  }
/**
 * moves elevator up until maximum elevation
 * @return
 */
  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < MAXIMUM_ELEVATION) {
        motor.setVoltage(UP_VOLTAGE);
        coroutine.yield();
      }
    }).named("Elevator Up");
  }


  /**
   * moves elevator down until minimum elevation
   * @return
   */
  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > MINIMUM_ELEVATOR) {
        motor.setVoltage(DOWN_VOLTAGE);
        coroutine.yield();
      }
    }).named("Elevator Down");
  }
  }