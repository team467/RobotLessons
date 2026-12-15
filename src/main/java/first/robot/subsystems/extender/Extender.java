package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final PIDController pid = new PIDController(10, 0.0, 1.0);
  



  public Extender() {
    motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    encoder = motor.getEncoder();
    setDefaultCommand(hold());
    pid.setTolerance(0.01);
  }

  public Command moveToSetpoint(double setpoint) {

    return run(coroutine -> {
      pid.reset();
      pid.setSetpoint(setpoint);
      double currentPos = encoder.getPosition().get();
      //while (Math.abs(setpoint - currentPos) > 0.01) {
      while (pid.atSetpoint() == false) {
        double voltage = pid.calculate(currentPos);
        motor.setVoltage(voltage);
        coroutine.yield();
        currentPos = encoder.getPosition().get();
      }
    
    }).named("Extender Move to Setpoint");
  }

 
  
  
  public Command out() {
    return run(coroutine -> {
      while (ExtenderConstants.EXTENDER_MAX_POSITION > encoder.getPosition().get()) {
        motor.setVoltage(ExtenderConstants.EXTENDER_OUT_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender Out");
  }

  public Command in() {
    return run(coroutine -> {
      while (ExtenderConstants.EXTENDER_MIN_POSITION < encoder.getPosition().get()) {
        motor.setVoltage(ExtenderConstants.EXTENDER_IN_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender In");
  }

  public Command hold() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(ExtenderConstants.EXTENDER_HOLD_VOLTAGE);
        coroutine.yield();
      }
    }).named("Extender Hold");
  }



}


