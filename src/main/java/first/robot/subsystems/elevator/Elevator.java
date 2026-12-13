package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.command3.Mechanism;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import first.robot.subsystems.extender.ExtenderConstants;


@Logged
public class Elevator implements Mechanism {
private final RelativeEncoder encoder;



  private final SparkMax motor;
  public Elevator() {
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_SPARK_MAX, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

  /** This is a command that moves the elevator to a specific setpoint. It will run until the elevator is 
  within 0.01 units of the setpoint, which is when it will stop the motor. */

  public Command moveToSetpoint (double setpoint) {
  return run (coroutine -> {
    pid.reset();
    pid.setSetpoint(setpoint);
    while (Math.abs(encoder.getPosition().get() - setpoint) > 0.01) {
      motor.setVoltage(pid.calculate(encoder.getPosition().get()));
      coroutine.yield();
    }
    motor.setVoltage(0);
  }).named("Move Elevator to Setpoint");
}

/** This is a command that hold the elevator in place when the key is released.
This is the deault command, and will run until inturrupted. */
  public Command hold() {
    return run(coroutine -> {
      while (true) {
  
        motor.setVoltage(0);
        coroutine.yield();
        
      }
    }).named("Hold");
  }

  /** This is a command that moves the elevator upwards. It will run until the elevator reaches it max height. */
  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < ElevatorConstants.ELEVATOR_UP_MAX_POSITION) {
  
        motor.setVoltage(ElevatorConstants.ALL_UP);
        coroutine.yield();
         
      }
    }).named("Elevator Up");
  }

  /** 
   * This is a command that moves the elevator downwards.
   * It will run until the elevator reaches its minimum height. 
   */
  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > ElevatorConstants.ELEVATOR_DOWN_MIN_POSITION) {

        motor.setVoltage(ElevatorConstants.ALL_DOWN);
        coroutine.yield();
      }
    }).named("Elevator Down");
  }
  private final PIDController pid = new PIDController(50, 0, 1);
}
