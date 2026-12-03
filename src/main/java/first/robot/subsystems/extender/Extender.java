package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
  private final SparkMax motor;
  private final RelativeEncoder encoder;

  public Extender() {
    motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }


  public Command out() {
    return run(coroutine -> {
      while (ExtenderConstants.EXTENDER_MAX_POSITION > encoder.getPosition().get()) {
        motor.setVoltage(ExtenderConstants.EXTENDER_OUT_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender Out");
  }

  public Command in() {
    return run(coroutine -> {
      while (ExtenderConstants.EXTENDER_MIN_POSITION < encoder.getPosition().get()) {
        motor.setVoltage(ExtenderConstants.EXTENDER_IN_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender In");
  }

  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(ExtenderConstants.EXTENDER_HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender Hold");
  }



}


