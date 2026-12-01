package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

// The elevator raises and lowers the claw (the y-axis). 
@Logged
public class Elevator implements Mechanism {
  private final SparkMax motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);

  public Elevator() {
    setDefaultCommand(hold());
  }

  public Command up() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(12);
        coroutine.yield();
      }
    }).named("Elevator Up");
  }

  public Command down() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(-12);
        coroutine.yield();
      }
    }).named("Elevator Down");
  }

  public Command hold() {
    return run(coroutine -> {
      motor.setVoltage(0);
      coroutine.yield();
    }).named("Elevator Hold");
  }
}