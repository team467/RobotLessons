package first.robot.subsystems.claw;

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
public class Claw implements Mechanism {
   private final SparkMax motor;
   private final RelativeEncoder encoder;
   //private final DigitalInput ballSensor;
   private final PIDController pid = new PIDController(20 , 0, 1);

    public Claw() {
        this.motor = Mechanical.createSparkMax(Schematic.CLAW_CAN_ID, MotorType.kBrushless);
        encoder = motor.getEncoder();
        //this.ballSensor = Mechanical.createDigitalInput(Schematic.CLAW_BALL_SENSOR_DIO);
        setDefaultCommand(hold());
        pid.setTolerance(0.01);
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
        }).named("Claw Move to Setpoint");
    }
    
    public Command open() {
        return run(coroutine -> {
            while (ClawConstants.CLAW_MAX_POSITION > encoder.getPosition().get()) {
                motor.setVoltage(ClawConstants.CLAW_OUT_VOLTAGE);
                coroutine.yield();
            }
        }).named("Claw Open");
    }

    public Command close() {
        return run(coroutine -> {
            while (ClawConstants.CLAW_MIN_POSITION < encoder.getPosition().get()) {
                motor.setVoltage(ClawConstants.CLAW_IN_VOLTAGE);
                coroutine.yield();
            }
        }).named("Claw Close");
    }

    public Command hold() {
        return run(coroutine -> {
            while (true) {
                motor.setVoltage(ClawConstants.CLAW_HOLD_VOLTAGE);
                coroutine.yield();
            }
        }).named("Claw Hold");
    }
}
