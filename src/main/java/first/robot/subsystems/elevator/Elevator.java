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
    private final PIDController pid = new PIDController(KP, 0.0, KD);


    private Distance setpoint = START_POSITION;


  @SuppressWarnings("OverridableMethodCallInConstructor")
  public Elevator() {
    this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

  public Command hold() {
   return run(coroutine -> {
      while (true) {
          motor.setVoltage(0);
          coroutine.yield();
      }
    }).named("Elevator Hold");
  }

  public Command up() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < (1.1)) { // Limit the elevator to 1.2 meters up
        motor.setVoltage(4.0); // Positive voltage (up to +12V) moves the elevator up
        coroutine.yield();
      }
    }).named("Elevator Up");
  }

  public Command down() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > (0.35)) { // Limit the elevator to 0.25 meters down
        motor.setVoltage(-4.0); // Negative voltage (down to -12V) moves the elevator down
        coroutine.yield();
      }
    }).named("Elevator Down");
  }
}
