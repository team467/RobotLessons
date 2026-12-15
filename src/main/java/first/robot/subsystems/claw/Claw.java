package first.robot.subsystems.claw;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

@Logged
public class Claw implements Mechanism{
private final RelativeEncoder encoder;

    private final SparkMax motor;
  public Claw() {
    this.motor = Mechanical.createSparkMax(Schematic.CLAW_SPARK_MAX, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }
  /**
   * This is a command that holds the claw in place when the key is released
   * This is the default command, and will run until interrupted. 
   * */
  public Command hold() {
    return run(coroutine -> {
      while (true) {
  
        motor.setVoltage(0);
        coroutine.yield();
        
      }
    }).named("Hold");
  }

  /*
    *This is a command that opens the claw. It will run until the claw reaches its maximum 
   * position. */
    public Command open() {
        return run(coroutine -> {
        while (encoder.getPosition().get() < ClawConstants.CLAW_OPEN_MAX_POSITION) {
    
            motor.setVoltage(ClawConstants.ALL_OPEN);
            coroutine.yield();
             
        }
        }).named("Claw Open");
  }

  /*
  *This is a command that closes the claw. It will run until the claw reaches its minimum 
   * position. */
    public Command close() {
        return run(coroutine -> {
        while (encoder.getPosition().get() > ClawConstants.FULL_RETRACT) {
    
            motor.setVoltage(ClawConstants.FULL_RETRACT);
            coroutine.yield();
             
        }
        }).named("Claw Close");
    }
}
