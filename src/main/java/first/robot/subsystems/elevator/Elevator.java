package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.RelativeEncoder;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

public class Elevator implements Mechanism {
 private final SparkMax motor;
 private RelativeEncoder encoder;

  public Elevator() {
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(level());
  }

  public Command level () {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(0);
        coroutine.yield();
      }
    }).named("Elevator Level");
  }
  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < 1.10) {
        motor.setVoltage(12);
        coroutine.yield();
      }
    }).named("Elevator Up");
  }

  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > 0.30) {
        motor.setVoltage(-12);
        coroutine.yield();
      }
    }).named("Elevator Down");
  }
  }