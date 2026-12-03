package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;


import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import com.revrobotics.RelativeEncoder;

@Logged
public class Elevator implements Mechanism {
private final SparkMax motor;
private final RelativeEncoder encoder;

  public Elevator() {
    this.motor = Mechanical.createSparkMax(
      Schematic.ELEVATOR_SPARK_MARK,
      MotorType.kBrushless
    );
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());


  }
// up command for elevator
  public Command up() {
    return run(coroutine -> {
      while(encoder.getPosition().get() < elevatorconstants.MAX_POSITION) {
        motor.setVoltage(elevatorconstants.MANUAL_VOLTAGE);
        
        coroutine.yield();
      }
      motor.setVoltage(elevatorconstants.HOLD_VOLTAGE);
    }).named("Elevator Out");
  }
//  down command for elevator
  public Command down() {
    return run(coroutine -> {
      while(encoder.getPosition().get() > elevatorconstants.MIN_POSITION) {
        motor.setVoltage(-elevatorconstants.MANUAL_VOLTAGE);
        coroutine.yield();
      }
      motor.setVoltage(elevatorconstants.HOLD_VOLTAGE);
    }).named("Elevator In");
    
  }
  //hold command for elevator
  public Command hold() {
    return run(coroutine -> {
        while (true) {
            motor.setVoltage(elevatorconstants.HOLD_VOLTAGE);
            coroutine.yield();
        }
    }).withPriority(Command.LOWEST_PRIORITY)
      .named("Elevator Hold");
}

}