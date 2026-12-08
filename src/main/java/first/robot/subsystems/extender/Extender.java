package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import com.revrobotics.RelativeEncoder;
import org.wpilib.math.controller.PIDController;

public class Extender implements Mechanism {

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final PIDController pid = new PIDController(40, 0, 1);

  public Extender() {
    this.motor = Mechanical.createSparkMax(
        Schematic.EXTENDER_SPARK_MAX,
        MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

  // out command for extender
  public Command out() {
    return run(coroutine -> {

      while (encoder.getPosition().get() < extenderconstants.MAX_POSITION) {
        motor.setVoltage(extenderconstants.MANUAL_VOLTAGE);
        coroutine.yield();
        encoder.getPosition().get();
      }

      motor.setVoltage(extenderconstants.HOLD_VOLTAGE);
    }).named("Extender Out");
  }

  // in command for extender
  public Command in() {
    return run(coroutine -> {

      while (encoder.getPosition().get() > extenderconstants.MIN_POSITION) {
        motor.setVoltage(-extenderconstants.MANUAL_VOLTAGE);
        coroutine.yield();
        encoder.getPosition().get();
      }

      motor.setVoltage(extenderconstants.HOLD_VOLTAGE);
    }).named("Extender In");
  }

  public Command moveToSetpoint(double setpoint) {
    return run(coroutine -> {
      pid.reset();
      pid.setSetpoint(setpoint);
      while (Math.abs(encoder.getPosition().get() - setpoint) > 0.000001) {
        double currentPosition = encoder.getPosition().get();
        double voltage = pid.calculate(currentPosition);
        motor.setVoltage(voltage);
        coroutine.yield();
      }
    }).named("Move to Setpoint");
  }

  // hold command for extender
  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(extenderconstants.HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).withPriority(Command.LOWEST_PRIORITY)
        .named("Extender Hold");
  }
}
