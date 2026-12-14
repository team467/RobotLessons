package first.robot.subsystems.claw;

import org.wpilib.math.controller.PIDController;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.discrete.DigitalInput;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;

/** The claw opens and closes its fingers to pick up and release the ball. */
@Logged
public class Claw implements Mechanism {

    public Claw() {
        setDefaultCommand(hold());
    }

    private final SparkMax motor = Mechanical.createSparkMax(Schematic.CLAW_CAN_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();

    private final DigitalInput ballSensor = Mechanical.createDigitalInput(Schematic.CLAW_BALL_SENSOR);

    private final PIDController pid = new PIDController(
        ClawConstants.kP,
        ClawConstants.kI,
        ClawConstants.kD
    );


    public boolean hasBall() {
        return ballSensor.get();
    }

    /** Returns how far open the fingers are, in radians (0 = closed). */
    public double getAngle() {
        return encoder.getPosition().get();
    }

    /**
     * Opens the claw wide enough to fit around (or let go of) the ball.
     * Finishes when it gets there, so it can be used in autonomous.
     */
    public Command open() {
        return pidToAngle(ClawConstants.OPEN_POSITION, "Claw Open");
    }

    public Command close() {
        return run(coroutine -> {
            while (!hasBall() && getAngle() > ClawConstants.CLOSED_POSITION + ClawConstants.POSITION_TOLERANCE) {
                motor.setVoltage(-ClawConstants.MANUAL_VOLTAGE);
                coroutine.yield();
            }
            motor.setVoltage(0.0);
        }).named("Claw Close");
    }

    public Command moveToAngle(double targetAngle) {
        return pidToAngle(targetAngle, "Claw Move To Angle");
    }

    private Command pidToAngle(double targetAngle, String name) {
        double target = Math.clamp(targetAngle, ClawConstants.CLOSED_POSITION, ClawConstants.MAX_POSITION);
        return run(coroutine -> {
            pid.reset();
            pid.setTolerance(ClawConstants.POSITION_TOLERANCE);
            pid.setSetpoint(target);

            while (!pid.atSetpoint()) {
                double newVoltage = pid.calculate(getAngle());
                motor.setVoltage(Math.clamp(newVoltage, -ClawConstants.MANUAL_VOLTAGE, ClawConstants.MANUAL_VOLTAGE));
                coroutine.yield();
            }
            motor.setVoltage(0.0);
        }).named(name);
    }

    /**
     * I dont wanna write comments anymore
     */
    public Command hold() {
        return run(coroutine -> {
            while (true) {
                motor.setVoltage(0.0);
                coroutine.yield();
            }
        }).named("Claw Hold");
    }
}
