package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.epilogue.Logged;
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
  public Command moveToSetpoint (double setpoint) {
  return run (coroutine -> {
    while (Math.abs(encoder.getPosition().get() - setpoint) > 0.01) {
      if (encoder.getPosition().get() < setpoint) {
        motor.setVoltage(ElevatorConstants.ALL_UP);
      } else {
        motor.setVoltage(ElevatorConstants.ALL_DOWN);
      }
      coroutine.yield();
    }
    motor.setVoltage(0);
  }).named("Move Elevator to Setpoint");
}
  public Command hold() {
    return run(coroutine -> {
      while (true) {
  
        motor.setVoltage(0);
        coroutine.yield();
        
      }
    }).named("Hold");
  }
  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < ElevatorConstants.ELEVATOR_UP_MAX_POSITION) {
  
        motor.setVoltage(ElevatorConstants.ALL_UP);
        coroutine.yield();
         
      }
    }).named("Elevator Up");
  }

  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > ElevatorConstants.ELEVATOR_DOWN_MIN_POSITION) {

        motor.setVoltage(ElevatorConstants.ALL_DOWN);
        coroutine.yield();
      }
    }).named("Elevator Down");
  }
}
