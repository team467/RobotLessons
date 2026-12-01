package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;



/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
private final RelativeEncoder encoder;



  private final SparkMax motor;
  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_SPARK_MAX, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

public Command moveToSetpoint (double setpoint) {
  return run (coroutine -> {
    while (Math.abs(encoder.getPosition().get() - setpoint) > 0.01) {
      if (encoder.getPosition().get() < setpoint) {
        motor.setVoltage(ExtenderConstants.FULL_EXTEND);
      } else {
        motor.setVoltage(ExtenderConstants.FULL_RETRACT);
      }
      coroutine.yield();
    }
    motor.setVoltage(0);
  }).named("Move Extender to Setpoint");
}
public Command hold() {
    return run(coroutine -> {
      while (true) {
        // Add code here to move the extender out.
        motor.setVoltage(0);
        coroutine.yield();
         
      }
    }).named("Hold");
  }
  public Command out() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < ExtenderConstants.EXTENDER_OUT_MAX_POSITION) {
        // Add code here to move the extender out.
        motor.setVoltage(ExtenderConstants.FULL_EXTEND);
        coroutine.yield();
         
      }
    }).named("Extender Out");
  }

  public Command in() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > ExtenderConstants.EXTENDER_IN_MIN_POSITION) {
        // Add code here to move the extender in.
        motor.setVoltage(ExtenderConstants.FULL_RETRACT);
        coroutine.yield();
      }
    }).named("Extender In");
  }

}
