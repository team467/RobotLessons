package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import static first.robot.subsystems.extender.ExtenderConstants.MAXIMUM_EXTEND;
import static first.robot.subsystems.extender.ExtenderConstants.MINIMUM_EXTEND;
import static first.robot.subsystems.extender.ExtenderConstants.IN_VOLTAGE;
import static first.robot.subsystems.extender.ExtenderConstants.OUT_VOLTAGE;
import static first.robot.subsystems.extender.ExtenderConstants.HOLD_VOLTAGE;
import org.wpilib.math.controller.PIDController;
/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
 private final SparkMax motor;
 private RelativeEncoder encoder;
 private final PIDController pid = new PIDController(30,0,1);

  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

  public Command moveToSetpoint(double setpoint) {
  return run(coroutine -> {
    pid.reset();
    pid.setSetpoint(setpoint);
      while (Math.abs(encoder.getPosition().get() - setpoint)>0.1) {
        double currentPosition = encoder.getPosition().get();
    double newVoltage = pid.calculate(currentPosition);
          motor.setVoltage(newVoltage);
        coroutine.yield();
      }
    }).named("Extender to Setpoint");
  }
/**
 * holds extender in place
 * @return
*/
  public Command hold () {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender Hold");
  }

  /**
   * moves extender out until maximum entension
   * @return
   */
  public Command out() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < MAXIMUM_EXTEND) {
        motor.setVoltage(OUT_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender Out");
  }

/**
 * moves extender in until minimum extension
 * @return
 */
  public Command in() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > MINIMUM_EXTEND) {
        motor.setVoltage(IN_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender In");
  }
}