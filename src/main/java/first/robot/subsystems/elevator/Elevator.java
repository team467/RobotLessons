package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;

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
  private final PIDController pid;

  public Elevator() {
    
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_SPARK_MAX_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    this.pid = new PIDController(10.0, 0.0, 0.0);
    setDefaultCommand(hold()); 
  }

  /**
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

  /*
   * @return a command that stops the elevator from moving
   */
  public Command hold() {
    return run(coroutine -> {
      // pid.reset();
      // double targetHeight = encoder.getPosition().get();
      // while (true) {
      //   double output = pid.calculate(encoder.getPosition().get(), targetHeight) + HOLD_VOLTAGE;
      //   motor.setVoltage(output);
      //   coroutine.yield();
      // }
      motor.setVoltage(HOLD_VOLTAGE);
      coroutine.yield();
    }).named("Elevator Hold");
  }

  /**
   * @param setpoint target height
   * @return a command that moves and holds the elevator at the setpoint
   */
  public Command moveToSetpoint(double setpoint) {
    return run(coroutine -> {
      pid.reset();
      while (Math.abs(encoder.getPosition().get() - setpoint) > 0.009) {
        double output = pid.calculate(encoder.getPosition().get(), setpoint) + HOLD_VOLTAGE;
        motor.setVoltage(output);
        coroutine.yield();
      }
    }).named("Elevator Setpoint");
  }
}
