package first.robot.subsystems.extender;

import static org.wpilib.units.Units.Meters;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.units.measure.Distance;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import static first.robot.subsystems.drive.DriveConstants.KD;
import static first.robot.subsystems.drive.DriveConstants.KP;
import static first.robot.subsystems.drive.DriveConstants.START_POSITION;

/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
  private final SparkMax motor;
  private final RelativeEncoder encoder;


    private Distance setpoint = START_POSITION;


  @SuppressWarnings("OverridableMethodCallInConstructor")
  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }
/**
 * returns a command that holds the extender in place by setting the motor voltage to zero.
 * 
 * @return
 */
  public Command hold() {
   return run(coroutine -> {
      while (true) {
          motor.setVoltage(0);
          coroutine.yield();
      }
    }).named("Extender Hold");
  }
/**
 * returns a command that moves the extender out until it reaches the maximum position.
 * 
 * @return
 */
  public Command out() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < (ExtenderConstants.EXTENDER_MAX_POSITION)) { // Limit the extender to 1 meter out
        double outputVolts = 4.0;
        motor.setVoltage(outputVolts); // Positive voltage (up to +12V) moves the extender out
        coroutine.yield();
      }

    }).named("Extender Out");
  }
/**
 * returns a command that moves the extender in until it reaches the minimum position.
 * 
 * @return
 */
  public Command in() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > (ExtenderConstants.EXTENDER_MIN_POSITION)) { // Limit the extender to 0 meters in
        double outputVolts = -4.0;
        motor.setVoltage(outputVolts); // Negative voltage (down to -12V) moves the extender in
        coroutine.yield();
      }

    }).named("Extender In");
  }
  /**
 * Returns a command that moves the extender to a specific setpoint using PID control.
 * @param setpoint The target extension distance.
 */
public Command moveToSetpoint(Distance setpoint) {
    return run(coroutine -> {
      pid.reset();
      pid.setSetpoint(setpoint.in(Meters));
        double toleranceMeters = 0.01; // Stop when within 1 cm of the target

        // Keep running while the distance from the target is greater than our tolerance
        while (Math.abs(encoder.getPosition().get() - setpoint.in(Meters)) > toleranceMeters) {
            double outputVolts = pid.calculate(encoder.getPosition().get());
            motor.setVoltage(outputVolts);
            coroutine.yield();
        }

        // Stop the motor once we arrive at the setpoint
        motor.setVoltage(0);
    }).named("Extender Move to Setpoint");
}

   private final PIDController pid = new PIDController(30, 0, 1);

}



