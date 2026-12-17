package first.robot.subsystems.elevator;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;


@Logged
public class Elevator implements Mechanism {
   private final SparkMax motor;
   private final RelativeEncoder encoder;
   private final PIDController pid = new PIDController(60 , 0, 1);

    public Elevator() {
        motor = Mechanical.createSparkMax(Schematic.ELEVATOR_CAN_ID, MotorType.kBrushless);
        encoder = motor.getEncoder();
        setDefaultCommand(hold());
        pid.setTolerance(0.05);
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
        }).named("Elevator Move to Setpoint P");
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
