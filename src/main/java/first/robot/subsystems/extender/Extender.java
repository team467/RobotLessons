package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import static first.robot.subsystems.extender.ExtenderConstants.maximumExtend;
import static first.robot.subsystems.extender.ExtenderConstants.minimumExtend;
import static first.robot.subsystems.extender.ExtenderConstants.inVoltage;
import static first.robot.subsystems.extender.ExtenderConstants.outVoltage;
import static first.robot.subsystems.extender.ExtenderConstants.holdVoltage;

/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
 private final SparkMax motor;
 private final RelativeEncoder encoder;

  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

/**
 * holds extender in place
 * @return
*/
  public Command hold () {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(holdVoltage);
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
      while (encoder.getPosition().get() < maximumExtend) {
        motor.setVoltage(outVoltage);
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
      while (encoder.getPosition().get() > minimumExtend) {
        motor.setVoltage(inVoltage);
        coroutine.yield();
      }
    }).named("Extender In");
  }
}