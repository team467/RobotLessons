package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.mechanical.Mechanical;

@Logged
public class Extender implements Mechanism {
    private final SparkMax motor = Mechanical.createSparkMax(3, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();

    private static final double MIN_METERS = 0.01;
    private static final double MAX_METERS = 1.09;

    private final PIDController pid = new PIDController(15, 0, 1);

    /** Default command: stops the extender motor when nothing else is running. */
    public Extender() {
        pid.setTolerance(0.005);
        setDefaultCommand(hold());
    }

    public double getPosition() {
        Double pos = encoder.getPosition().get();
        if (pos == null) {
            return MIN_METERS;
        }
        return pos;
    }

    /** Manually extend the extender until it reaches the maximum position. */
    public Command out() {
        return run(coroutine -> {
            while (getPosition() < MAX_METERS) {
                motor.setVoltage(12);
                coroutine.yield();
            }
        }).named("Extender Out");
    }

    /** Manually retract the extender until it reaches the minimum position. */
    public Command in() {
        return run(coroutine -> {
            while (getPosition() > MIN_METERS) {
                motor.setVoltage(-12);
                coroutine.yield();
            }
        }).named("Extender In");
    }

    /** Default command: stops the extender motor when nothing else is running. */
    public Command hold() {
        return run(coroutine -> {
            motor.setVoltage(0);
            coroutine.yield();
        }).named("Extender Hold");
    }

    /** Moves the extender to a specific setpoint using PID control. */
    public Command moveToSetpoint(double setpoint) {
        return run(coroutine -> {
            pid.reset();
            pid.setSetpoint(setpoint);

            while (!pid.atSetpoint()) {
                double currentPosition = getPosition();
                double newVoltage = pid.calculate(currentPosition);

                motor.setVoltage(newVoltage);
                coroutine.yield();
            }
        }).named("Extender Move To Setpoint");
    }
}
