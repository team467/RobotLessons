package first.robot.subsystems.claw;

import static first.robot.subsystems.claw.ClawConstants.*;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

/** The claw opens and closes its fingers to pick up and release the ball. */
@Logged
public class Claw implements Mechanism {
  private final SparkMax motor = Mechanical.createSparkMax(Schematic.CLAW_CAN_ID, MotorType.kBrushless);
  private final RelativeEncoder encoder = motor.getEncoder();

  public Claw() {
    setDefaultCommand(hold());
  }

  /** Returns the claw angle in radians. */
  public double getPosition() {
    Double pos = encoder.getPosition().get();
    // The encoder can return nothing before it has a reading, so fall back to the minimum.
    if (pos == null) {
      return MIN_ANGLE;
    }
    return pos;
  }

  /** Manually open the claw until it reaches the maximum angle. */
  public Command open() {
    return run(coroutine -> {
      while (getPosition() < MAX_ANGLE) {
        motor.setVoltage(MANUAL_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Open");
  }

  /** Manually close the claw until it reaches the minimum angle. */
  public Command close() {
    return run(coroutine -> {
      while (getPosition() > MIN_ANGLE) {
        motor.setVoltage(-MANUAL_VOLTAGE);
        coroutine.yield();
      }
    }).named("Claw Close");
  }

  /** Default command: keeps a light squeeze on the claw when nothing else is running. */
  public Command hold() {
    return run(coroutine -> {
      motor.setVoltage(HOLD_VOLTAGE);
      coroutine.yield();
    }).named("Claw Hold");
  }
}