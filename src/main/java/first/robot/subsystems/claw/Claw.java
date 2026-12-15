package first.robot.subsystems.claw;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.RelativeEncoder;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

public class Claw implements Mechanism {
  private final SparkMax motor;
  private RelativeEncoder encoder;


  public Claw() {
this.motor = Mechanical.createSparkMax(Schematic.CLAW_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }
/**
 * holds claw in place
 * @return
 */
  public Command hold () {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(ClawConstants.HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Hold");
  }
/**
 * opens claw
 * @return
 */
  public Command open() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < ClawConstants.OPEN) {
        motor.setVoltage(ClawConstants.OPEN_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Open"); 
  }
/**
 * closes claw
 * @return
 */
  public Command close() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > ClawConstants.CLOSED) {
        motor.setVoltage(ClawConstants.CLOSED_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Close");
  }
}