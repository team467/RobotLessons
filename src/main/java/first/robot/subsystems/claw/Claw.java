package first.robot.subsystems.claw;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;

@Logged
public class Claw implements Mechanism {

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final PIDController pid;

  public Claw() 
  {
    this.motor = Mechanical.createSparkMax(Schematic.CLAW_SPARK_MAX_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    this.pid = new PIDController(2.0, 0.0, 0.05);
    setDefaultCommand(hold());
  }


    /**
   * Moves the extender to a target position using PID control.
   *
   * @param targetPosition the desired position in meters
   * @return a command that moves the extender to the setpoint
   */
  public Command moveToAngle(double targetAngle) {
    return run(coroutine -> {
      pid.reset();
      pid.setSetpoint(targetAngle);

      double currentPosition;
      // Run PID loop until currentPosition equals targetPosition
      while ((currentPosition = encoder.getPosition().get()) != targetAngle) 
      {
        // double currentPosition = encoder.getPosition().get();
        double newVoltage = pid.calculate(currentPosition);

        motor.setVoltage(newVoltage);
        coroutine.yield();
      }
    }).named("Claw Move To Angle");
  }


  public Command open() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(4.0);
        coroutine.yield();
      }
    }).named("Claw Open");
  }

  public Command close() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(-4.0);
        coroutine.yield();
      }
    }).named("Claw Close");
  }

  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(0.0);
        coroutine.yield();
      }
    }).named("Claw Hold");
  }
}