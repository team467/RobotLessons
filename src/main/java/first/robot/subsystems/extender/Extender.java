package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
 private final SparkMax motor;
  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    setDefaultCommand(hold());
  }

  public Command hold () {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(0);
        coroutine.yield();
      }
    }).named("Extender Hold");
  }
  public Command out() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(12);
        coroutine.yield();
      }
    }).named("Extender Out");
  }

  public Command in() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(-12);
        coroutine.yield();
      }
    }).named("Extender In");
  }

}
