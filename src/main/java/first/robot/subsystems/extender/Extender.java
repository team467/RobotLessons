package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.mechanical.Mechanical;


@Logged
public class Extender implements Mechanism {
  private final SparkMax motor = Mechanical.createSparkMax(3, MotorType.kBrushless);
  private final RelativeEncoder encoder = motor.getEncoder();

  // the limits in meters of the extender, from the sim table (0.00 to 1.10)
  private static final double MIN_METERS = 0.01;
  private static final double MAX_METERS = 1.09;
// a little bit of a buffer to avoid hitting the end of the sim table which can cuause the motors to burn out
  public Extender() {
    setDefaultCommand(hold());
  }

  public double getPosition() {
    Double pos = encoder.getPosition().get();
    if (pos == null) {
      return MIN_METERS;
    }
    return pos;
  }

  public Command out() {
    return run(coroutine -> {
      while (getPosition() < MAX_METERS) {
        motor.setVoltage(12);
        coroutine.yield();
      }
    }).named("Extender Out");
  }

  public Command in() {
    return run(coroutine -> {
      while (getPosition() > MIN_METERS) {
        motor.setVoltage(-12);
        coroutine.yield();
      }
    }).named("Extender In");
  }

  public Command hold() {
    return run(coroutine -> {
      motor.setVoltage(0);
      coroutine.yield();
    }).named("Extender Hold");
  }
}