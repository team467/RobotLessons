package first.robot.subsystems.elevator;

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

/** The elevator raises and lowers the claw on a pulley (the y-axis). */
@Logged
public class Elevator implements Mechanism {
  private final SparkMax motor;
  private final RelativeEncoder encoder;


    private Distance setpoint = START_POSITION;


  @SuppressWarnings("OverridableMethodCallInConstructor")
  public Elevator() {
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }
/**
 * returns a command that holds the elevator in place by setting the motor voltage to zero. 
 * @return
 */
  public Command hold() {
   return run(coroutine -> {
      while (true) {
          motor.setVoltage(0);
          coroutine.yield();
      }
    }).named("Elevator Hold");
  }
/**
 * returns a command that moves the elevator up until it reaches the maximum position.
 * @return
 */
  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < (ElevatorConstants.ELEVATOR_MAX_POSITION)) { // Limit the elevator to 1.2 meters up
        double outputVolts = 4.0;
        motor.setVoltage(outputVolts); // Positive voltage (up to +12V) moves the elevator up
        coroutine.yield();
      }
    }).named("Elevator Up");
  }
/**
 * returns a command that moves the elevator down until it reaches the minimum position.
 * @return
 */
  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > (ElevatorConstants.ELEVATOR_MIN_POSITION)) { // Limit the elevator to 0.25 meters down
        double outputVolts = -4.0;
        motor.setVoltage(outputVolts); // Negative voltage (down to -12V) moves the elevator down
        coroutine.yield();
      }
    }).named("Elevator Down");
  }
    /**
 * Returns a command that moves the elevator to a specific setpoint using PID control.
 * @param setpoint The target elevation distance.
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
    }).named("Elevator Move to Setpoint");
}

   private final PIDController pid = new PIDController(25, 0, 1);

}
