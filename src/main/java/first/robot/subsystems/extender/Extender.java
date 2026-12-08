package first.robot.subsystems.extender;
import org.wpilib.math.controller.PIDController;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import com.revrobotics.RelativeEncoder;

/** The extender slides the claw in and out on a pulley. */
@Logged
public class Extender implements Mechanism {

    public Extender() {
        setDefaultCommand(hold());
    }

    private final SparkMax motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();

    private final PIDController pid = new PIDController(
        ExtenderConstants.kP,
        ExtenderConstants.kI,
        ExtenderConstants.kD
    );

    /**
     * Manually moves the extender out until it reaches the maximum position.
     */
    public Command out() {
        return run(coroutine -> {
            while (encoder.getPosition().get() < ExtenderConstants.MAX_POSITION) {
                motor.setVoltage(ExtenderConstants.MANUAL_VOLTAGE);
                coroutine.yield();
            }
        }).named("Extender Out");
    }

    /**
     * Manually moves the extender in until it reaches the minimum position.
     */
    public Command in() {
        return run(coroutine -> {
            while (encoder.getPosition().get() > ExtenderConstants.MIN_POSITION) {
                motor.setVoltage(-ExtenderConstants.MANUAL_VOLTAGE);
                coroutine.yield();
            }
        }).named("Extender In");
    }

    /**
     * Stops the extender motor and holds it in place.
     */
    public Command hold() {
        return run(coroutine -> {
            while (true) {
                motor.setVoltage(0.0);
                coroutine.yield();
            }
        }).named("Extender Hold");
    }

    /**
     * Smoothly moves the extender to a target position using a PID controller.
     */
    public Command moveToSetpoint(double targetPosition) {
        return run(coroutine -> {
            pid.reset();
            pid.setTolerance(ExtenderConstants.POSITION_TOLERANCE);
            pid.setSetpoint(targetPosition);

            while (!pid.atSetpoint()) {
                double newVoltage = pid.calculate(encoder.getPosition().get());
                motor.setVoltage(newVoltage);
                coroutine.yield();
            }
        }).named("Extender Move To Setpoint");
    }
}