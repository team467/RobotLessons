package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;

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

/** This is a command that moves the extender to a setpoint. It will run until the extender is 
  within 0.01 units of the setpoint, which is when it will stop the motor. */
public Command moveToSetpoint (double setpoint) {
  return run (coroutine -> {
    pid.reset();
    pid.setSetpoint(setpoint);
    while (Math.abs(encoder.getPosition().get() - setpoint) > 0.01) {
      motor.setVoltage(pid.calculate(encoder.getPosition().get()));
      coroutine.yield();
    }
    motor.setVoltage(0);
  }).named("Move Extender to Setpoint");
}
/** This is a command that hold the extender in place when the key is released.
This is the deault command, and will run until inturrupted. */
public Command hold() {
    return run(coroutine -> {
      while (true) {
        // Add code here to move the extender out.
        motor.setVoltage(0);
        coroutine.yield();
         
      }
    }).named("Hold");
  }

  /** This is a command that moves the extender out. It will run until the extender reaches its maximum 
  * position. */
  public Command out() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < ExtenderConstants.EXTENDER_OUT_MAX_POSITION) {
        // Add code here to move the extender out.
        motor.setVoltage(ExtenderConstants.FULL_EXTEND);
        coroutine.yield();
         
      }
    }).named("Extender Out");
  }
 /**This is a command that moves the extender in. It will run until the extender reaches its minimum 
  * position. */
  public Command in() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > ExtenderConstants.EXTENDER_IN_MIN_POSITION) {
        // Add code here to move the extender in.
        motor.setVoltage(ExtenderConstants.FULL_RETRACT);
        coroutine.yield();
      }
    }).named("Extender In");
  }
 private final PIDController pid = new PIDController(50, 0, 1);

}
