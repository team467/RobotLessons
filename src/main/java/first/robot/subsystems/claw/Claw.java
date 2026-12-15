package first.robot.subsystems.claw;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.RelativeEncoder;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import static first.robot.subsystems.claw.ClawConstants.OPEN;
import static first.robot.subsystems.claw.ClawConstants.CLOSED;
import static first.robot.subsystems.claw.ClawConstants.OPEN_VOLTAGE;
import static first.robot.subsystems.claw.ClawConstants.CLOSED_VOLTAGE;
import static first.robot.subsystems.claw.ClawConstants.HOLD_VOLTAGE;

public class Claw implements Mechanism {
  private final SparkMax motor;
  private RelativeEncoder encoder;


  public Claw() {
this.motor = Mechanical.createSparkMax(Schematic.CLAW_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

  public Command hold () {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Hold");
  }

  public Command open() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < OPEN) {
        double currentPosition = encoder.getPosition().get();
        motor.setVoltage(ClawConstants.OPEN_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Open"); 
  }

  public Command close() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > CLOSED) {
        double currentPosition = encoder.getPosition().get();
        motor.setVoltage(ClawConstants.CLOSED_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Close");
  }
}