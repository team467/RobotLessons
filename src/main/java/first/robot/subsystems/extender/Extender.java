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
  private final PIDController pid = new PIDController(10, 0, 0);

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
      Double pos = encoder.getPosition().get();

      while (encoder.getPosition().get() < extenderconstants.MAX_POSITION) {
        motor.setVoltage(extenderconstants.MANUAL_VOLTAGE);
        coroutine.yield();
        pos = encoder.getPosition().get();
      }

      motor.setVoltage(extenderconstants.HOLD_VOLTAGE);
    }).named("Extender Out");
  }

  // in command for extender
  public Command in() {
    return run(coroutine -> {
      Double pos = encoder.getPosition().get();

      while (encoder.getPosition().get() > extenderconstants.MIN_POSITION) {
        motor.setVoltage(-extenderconstants.MANUAL_VOLTAGE);
        coroutine.yield();
        pos = encoder.getPosition().get();
      }

      motor.setVoltage(extenderconstants.HOLD_VOLTAGE);
    }).named("Extender In");
  }

  public Command moveToSetpoint(double targetPosition) {
    return run(coroutine -> {
      pid.reset();
      pid.setSetpoint(targetPosition);

      Double pos = encoder.getPosition().get();

      while (pos != null &&
          Math.abs(targetPosition - pos) > extenderconstants.TOLERANCE) {

        double newVoltage = pid.calculate(pos);
        motor.setVoltage(newVoltage);

        motor.setVoltage(newVoltage);

        coroutine.yield();
        pos = encoder.getPosition().get();

        coroutine.yield();
        pos = encoder.getPosition().get();
      }

      motor.setVoltage(extenderconstants.HOLD_VOLTAGE);
    }).named("Extender Setpoint");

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
