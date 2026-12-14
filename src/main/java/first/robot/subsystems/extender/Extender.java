package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.units.measure.Distance;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

import static first.robot.subsystems.extender.ExtenderConstants.*;
import static org.wpilib.units.Units.Meters;

import java.awt.event.KeyEvent;

/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final PIDController pid = new PIDController(KP, KI, KD);

  public Extender() 
  {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_SPARK_MAX_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold()); 
  }

  /**
   * Moves the extender to a target position using PID control.
   *
   * @param targetPosition the desired position in meters
   * @return a command that moves the extender to the setpoint
   */
  public Command moveToSetpoint(double targetPosition) {
    return run(coroutine -> {

      pid.reset();
      pid.setSetpoint(targetPosition);

      // while (true) 
      // {
      //   double currentPosition = encoder.getPosition().get();
      //   double newVoltage = pid.calculate(currentPosition);

      //   motor.setVoltage(newVoltage);
      //   coroutine.yield();
      // }

      double currentPosition;
      // Run PID loop until currentPosition equals targetPosition
      while (Math.abs((currentPosition = encoder.getPosition().get()) - targetPosition) > 0.009) 
      {
        // double currentPosition = encoder.getPosition().get();
        double newVoltage = pid.calculate(currentPosition);

        motor.setVoltage(newVoltage);

        System.out.println("extending the arm : " + newVoltage);
        coroutine.yield();
      }
    }).named("Extender Move To Setpoint");
  }

  /**
   * Manually move the extender out until it reaches the maximum position.
   *
   * @return a command that moves the extender outward
   */
  public Command out() {
    return run(coroutine -> {
      // Stop before reaching the outer physical limit
      while (encoder.getPosition().get() < MAX_POSITION) {
        motor.setVoltage(MANUAL_VOLTAGE);
        coroutine.yield();
      }
      motor.setVoltage(HOLD_VOLTAGE);
    }).named("Extender Out");
  }

  /**
   * Manually move the extender in until it reaches the minimum position.
   *
   * @return a command that moves the extender inward
   */
  public Command in() {
    return run(coroutine -> {
      // Stop before reaching the inner physical limit
      while (encoder.getPosition().get() > MIN_POSITION) {
        motor.setVoltage(-MANUAL_VOLTAGE);
        coroutine.yield();
      }
      motor.setVoltage(HOLD_VOLTAGE);
    }).named("Extender In");
  }

  /**
   * Hold the extender in place by applying zero voltage.
   *
   * @return a command that stops the extender from moving
   */
  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender Hold");
  }
}
