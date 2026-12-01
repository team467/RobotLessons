package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.RelativeEncoder;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

import static first.robot.subsystems.elevator.ElevatorConstants.maximumElevation;
import static first.robot.subsystems.elevator.ElevatorConstants.minimumElevation;
import static first.robot.subsystems.elevator.ElevatorConstants.levelVoltage;
import static first.robot.subsystems.elevator.ElevatorConstants.upVoltage;
import static first.robot.subsystems.elevator.ElevatorConstants.downVoltage;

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
        motor.setVoltage(levelVoltage);
        coroutine.yield();
      }
    }).named("Elevator Level");
  }
  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < maximumElevation) {
        motor.setVoltage(upVoltage);
        coroutine.yield();
      }
    }).named("Elevator Up");
  }

  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > minimumElevation) {
        motor.setVoltage(downVoltage);
        coroutine.yield();
      }
    }).named("Elevator Down");
  }
  }