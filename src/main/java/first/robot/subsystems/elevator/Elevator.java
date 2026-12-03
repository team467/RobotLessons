package first.robot.subsystems.elevator;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;


@Logged
public class Elevator implements Mechanism {
   private final SparkMax motor;
   private final RelativeEncoder encoder;

    public Elevator() {
        motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
        encoder = motor.getEncoder();
        setDefaultCommand(hold());
    }

    public Command up() {
        return run(coroutine -> {
            while (ElevatorConstants.ELEVATOR_MAX_POSITION > encoder.getPosition().get()) {
                motor.setVoltage(ElevatorConstants.ELEVATOR_UP_VOLTAGE);
                coroutine.yield();
            }
        }).named("Elevator Up");
    }

    public Command down() {
        return run(coroutine -> {
            while (ElevatorConstants.ELEVATOR_MIN_POSITION < encoder.getPosition().get()) {
                motor.setVoltage(ElevatorConstants.ELEVATOR_DOWN_VOLTAGE);
                coroutine.yield();
            }
        }).named("Elevator Down");
    }

    public Command hold() {
        return run(coroutine -> {
            while (true) {
                motor.setVoltage(ElevatorConstants.ELEVATOR_HOLD_VOLTAGE);
                coroutine.yield();
            }
        }).named("Elevator Hold"); 
    }
}
