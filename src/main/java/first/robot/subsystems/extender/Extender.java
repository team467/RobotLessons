package first.robot.subsystems.extender;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

import static first.robot.subsystems.extender.ExtenderConstants.*;

/**
 * Controls the extender, which moves the claw in and out using a pulley.
 */
@Logged
public class Extender implements Mechanism {

    // Motor that moves the extender
    private final SparkMax motor;

    // Tracks how far the extender has moved
    private final RelativeEncoder encoder;

    /**
     * Sets up the motor and encoder.
     * Uses hold as the default command.
     */
    public Extender() {
        this.motor = Mechanical.createSparkMax(
            Schematic.EXTENDER_CAN_ID,
            MotorType.kBrushless
        );

        this.encoder = motor.getEncoder();

        setDefaultCommand(hold());
    }

    /**
     * Moves the extender out until it reaches the extended position.
     */
    public Command out() {
        return run(coroutine -> {

            // Keep moving until the extender reaches its target
            while (encoder.getPosition().get() < EXTENDED_POSITION) {
                motor.setVoltage(EXTEND_VOLTAGE);
                coroutine.yield();
            }

            // Stop the motor when it reaches the target
            motor.setVoltage(STOP_VOLTAGE);

        }).named("Extender Out");
    }

    /**
     * Stops the extender when no other command is running.
     */
    public Command hold() {
        return run(coroutine -> {
            while (true) {
                motor.setVoltage(STOP_VOLTAGE);
                coroutine.yield();
            }
        }).named("Hold");
    }

    /**
     * Moves the extender in until it reaches the retracted position.
     */ 
    public Command in() {
        return run(coroutine -> {

            // Keep moving until the extender is fully retracted
            while (encoder.getPosition().get() > RETRACTED_POSITION) {
                motor.setVoltage(RETRACT_VOLTAGE);
                coroutine.yield();
            }

            // Stop the motor when it reaches the target
            motor.setVoltage(STOP_VOLTAGE);

        }).named("Extender In");
    }
}