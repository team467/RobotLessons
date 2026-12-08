package first.robot.subsystems.claw;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.discrete.DigitalInput;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

/** The claw opens and closes on a pulley (the y-axis). */
@Logged
public class Claw implements Mechanism {
  private final SparkMax motor;
  private final DigitalInput ballSensor;
  private final RelativeEncoder encoder;

  @SuppressWarnings("OverridableMethodCallInConstructor")
  public Claw() {
    this.motor = Mechanical.createSparkMax(Schematic.CLAW_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    this.ballSensor = Mechanical.createDigitalInput(Schematic.CLAW_BALL_SENSOR_DIO);
    setDefaultCommand(hold());
  }

  /**
   * Returns a command that holds the claw in place by setting the motor voltage to zero.
   * Runs at LOWEST_PRIORITY so open() and close() can take over when triggered.
   */
  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(0);
        coroutine.yield();
      }
    }).withPriority(Command.LOWEST_PRIORITY).named("Claw Hold");
  }

  /**
   * Returns a command that moves the claw open until it reaches the maximum position.
   */
  public Command open() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < ClawConstants.CLAW_MAX_POSITION) {
        motor.setVoltage(4.0);
        coroutine.yield();
      }
    }).named("Claw Open");
  }

  /**
   * Returns a command that moves the claw closed until it reaches the minimum position.
   */
  public Command close() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > ClawConstants.CLAW_MIN_POSITION) {
        motor.setVoltage(-4.0);
        coroutine.yield();
      }
    }).named("Claw Close");
  }
}
