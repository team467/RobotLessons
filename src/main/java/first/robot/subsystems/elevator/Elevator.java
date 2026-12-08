package first.robot.subsystems.elevator;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

@Logged
public class Elevator implements Mechanism {

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final PIDController pid = new PIDController(40, 0, 1);
// Defines the class and the variables 
  public Elevator() {
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_NEO_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }
/**
 * Moves the elevator up until it reaches the maximum position defined in ElevatorConstants.
 * @return
 */
  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < ElevatorConstants.ELEVATOR_MAX_POSITION) {
        motor.setVoltage(6);
        coroutine.yield();
      }
      
    }).named("Up");
  }
/**
 * 
 * Moves the elevator down until it reaches the minimum position defined in ElevatorConstants.
 * @return
 */
  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > ElevatorConstants.ELEVATOR_MIN_POSITION) {
        motor.setVoltage(-6);
        coroutine.yield();
      }
    }).named("Down");
  }
/**
 * Holds the elevator in its current position by setting the motor voltage to 0.
 * @return
 */
  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(0);
        coroutine.yield();
      }
    }).named("Elevator Hold");
  }
  public Command moveToSetpoint(double setpoint) {
    return run(coroutine -> {
      pid.reset();
      pid.setSetpoint(setpoint);
      while (Math.abs(encoder.getPosition().get() - setpoint) > 0.000001) {
        double currentPosition =  encoder.getPosition().get();
        double voltage = pid.calculate(currentPosition);
        motor.setVoltage(voltage);
        coroutine.yield(); 
      }
    }).named("Move to Setpoint");
  }}
