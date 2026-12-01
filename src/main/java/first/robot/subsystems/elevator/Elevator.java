package first.robot.subsystems.elevator;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import first.robot.Schematic;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import first.robot.mechanical.Mechanical;

import com.revrobotics.RelativeEncoder;

/** The elevator raises and lowers the extender mechanism. */
@Logged
public class Elevator implements Mechanism {

    public Elevator() {
        setDefaultCommand(hold());
    }

    private final SparkMax motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();

    /**
     * Manually raises the elevator until it reaches the maximum height.
     */
    public Command up() {
        return run(coroutine -> {
            while (encoder.getPosition().get() < ElevatorConstant.MAX_POSITION) {
                motor.setVoltage(ElevatorConstant.MANUAL_VOLTAGE);
                coroutine.yield();
            }
        }).named("Elevator Up");
    }

    /**
     * Manually lowers the elevator until it reaches the minimum height.
     */
    public Command down() {
        return run(coroutine -> {
            while (encoder.getPosition().get() > ElevatorConstant.MIN_POSITION) {
                motor.setVoltage(-ElevatorConstant.MANUAL_VOLTAGE);
                coroutine.yield();
            }
        }).named("Elevator Down");
    }

    /**
     * Stops the elevator motor and holds it in place.
     */
    public Command hold() {
        return run(coroutine -> {
            while (true) {
                motor.setVoltage(0.0);
                coroutine.yield();
            }
        }).named("Elevator Hold");
    }
}