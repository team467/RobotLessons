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
   private final PIDController pid = new PIDController(KP, 0.0, KD);


    private Distance setpoint = START_POSITION;


  @SuppressWarnings("OverridableMethodCallInConstructor")
  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

  public Command hold() {
   return run(coroutine -> {
      while (true) {
          motor.setVoltage(0);
          coroutine.yield();
      }
    }).named("Extender Hold");
  }

  public Command out() {
    return run(coroutine -> {
      while (encoder.getPosition().get() < (1.0)) { // Limit the extender to 1 meter out
        motor.setVoltage(4.0); // Positive voltage (up to +12V) moves the extender out
        coroutine.yield();
      }
    }).named("Extender Out");
  }

  public Command in() {
    return run(coroutine -> {
      while (encoder.getPosition().get() > (0.1)) { // Limit the extender to 0 meters in
        motor.setVoltage(-4.0); // Negative voltage (down to -12V) moves the extender in
        coroutine.yield();
      }
    }).named("Extender In");
  }
}



