package first.robot.subsystems.elevator;
import org.wpilib.math.controller.PIDController;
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


    private final PIDController pid = new PIDController(
        ElevatorConstants.kP,
        ElevatorConstants.kI,
        ElevatorConstants.kD
    );

    /**
     * Manually raises the elevator until it reaches the maximum height.
     */
    public Command up() {
        return run(coroutine -> {
            while (encoder.getPosition().get() < ElevatorConstants.MAX_POSITION) {
                motor.setVoltage(ElevatorConstants.MANUAL_VOLTAGE);
                coroutine.yield();
            }
        }).named("Elevator Up");
    }


    /**
     * Smoothly moves the elevator to a target height using a PID controller.
     */
    public Command moveToSetpoint(double targetPosition) {
        return run(coroutine -> {
            pid.reset();
            pid.setTolerance(ElevatorConstants.POSITION_TOLERANCE);
            pid.setSetpoint(targetPosition);

            while (!pid.atSetpoint()) {
                double newVoltage = ElevatorConstants.kG + pid.calculate(encoder.getPosition().get());
                motor.setVoltage(newVoltage);
                coroutine.yield();
            }
        }).named("Elevator Move To Setpoint");
    }

    /**
     * Manually lowers the elevator until it reaches the minimum height.
     */
    public Command down() {
        return run(coroutine -> {
            while (encoder.getPosition().get() > ElevatorConstants.MIN_POSITION) {
                motor.setVoltage(-ElevatorConstants.MANUAL_VOLTAGE);
                coroutine.yield();
            }
        }).named("Elevator Down");
    }

    /**
     * Holds the elevator in place, applying just enough voltage to cancel gravity.
     */
    public Command hold() {
        return run(coroutine -> {
            while (true) {
                motor.setVoltage(ElevatorConstants.kG);
                coroutine.yield();
            }
        }).named("Elevator Hold");
    }
}