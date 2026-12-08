package first.robot.subsystems.extender;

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
public class Extender implements Mechanism {

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final PIDController pid = new PIDController(40, 0, 1);
  
//Defines the class and the varibles 
  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }
/**
 * Moves the extender out until it reaches the maximum position defined in ExtenderConstants.
 * @return
 */
  public Command out() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < 1.1) {
        motor.setVoltage(6);
        coroutine.yield();
      }
    }).named("Out");
  }
/**
 * Moves the extender in until it reaches the minimum postion definded in ExtenderConstants
 * @return
 */
  public Command in() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > 0) {
        motor.setVoltage(-6);
        coroutine.yield();
      }
    }).named("In");
  }
/**
 * Holds the Extender in place by setting the volatge to 0 
 * @return
 */
  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(0);
        coroutine.yield();
      }
    }).named("Extender Hold");
  }
public Command moveToSetpoint(double setpoint) {
    return run(coroutine -> {
      pid.reset();
      pid.setSetpoint(setpoint);
      while (Math.abs(encoder.getPosition().get() - setpoint) > 0.000001) {
        double currentPosition =  encoder.getPosition().get();
        double voltage = pid.calculate(currentPosition); // Simple proportional control
        motor.setVoltage(voltage);
        coroutine.yield();
      }
    }).named("Move to Setpoint");
  }}