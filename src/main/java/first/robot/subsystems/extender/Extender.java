package first.robot.subsystems.extender;

import static org.wpilib.units.Units.Meters;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.units.measure.Distance;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import first.robot.Schematic;
import first.robot.mechanical.Mechanical;
import static first.robot.subsystems.drive.DriveConstants.KD;
import static first.robot.subsystems.drive.DriveConstants.KP;
import static first.robot.subsystems.drive.DriveConstants.MAX_VOLTS;
import static first.robot.subsystems.drive.DriveConstants.START_POSITION;
import static first.robot.subsystems.drive.DriveConstants.TOLERANCE;

/** The extender slides the claw in and out on a pulley (the x-axis). */
@Logged
public class Extender implements Mechanism {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
    private final PIDController pid = new PIDController(KP, 0.0, KD);


    private Distance setpoint = START_POSITION;


  @SuppressWarnings("OverridableMethodCallInConstructor")
  public Extender() {
    this.motor = Mechanical.createSparkMax(Schematic.EXTENDER_CAN_ID, MotorType.kBrushless);
    this.encoder = motor.getEncoder();
    setDefaultCommand(hold());
  }

  /**
   * The default command: holds the robot stationary at its current position using closed-loop PID.
   *
   * <p>Runs at {@link Command#LOWEST_PRIORITY} so that any manual driving or autonomous trajectory
   * takes precedence when active.
   *
   * @return continuous default holding command
   */
  public Command hold() {
    StateMachine sm = new StateMachine("Drive Hold [FSM]");
    var holding = sm.addState(
        runRepeatedly(() -> {
          if (RobotBase.isDisabled()) {
            setpoint = getPosition();
          }
          driveTowardSetpoint();
        }).named("Drive Hold"));
    holding.onEnter(() -> {
      if (RobotBase.isDisabled() || !atSetpoint()) {
        Distance pos = getPosition();
        setpoint = pos.isNear(START_POSITION, TOLERANCE) ? START_POSITION : pos;
        pid.reset();
      }
    });
    sm.setInitialState(holding);
    return run(coroutine -> coroutine.await(sm))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drive Hold");
  }

    public boolean atSetpoint() {
    return getPosition().isNear(setpoint, TOLERANCE);
  }

    private void driveTowardSetpoint() {
    driveTowardSetpoint(MAX_VOLTS);
  }

  private void driveTowardSetpoint(double maxVolts) {
    double pos = getPosition().in(Meters);
    double volts = pid.calculate(pos, setpoint.in(Meters));
    motor.setVoltage(Math.clamp(volts, -maxVolts, maxVolts));
  }

  public Command out() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(4.0); // Positive voltage (up to +12V) moves the extender out
        coroutine.yield();
      }
    }).named("Extender Out");
  }

  public Command in() {
    return run(coroutine -> {
      while (true) {
        motor.setVoltage(-4.0); // Negative voltage (down to -12V) moves the extender in
        coroutine.yield();
      }
    }).named("Extender In");
  }

    public Distance getPosition() {
    Double pos = encoder.getPosition().get();
    if (pos == null) {
      return START_POSITION;
    }
    return Meters.of(pos);
  }
    public Command hold() {
    return StateMachine.builder("Extender Hold")
        .requiring(this)
        .withPriority(Command.LOWEST_PRIORITY)
        .executing(
            () -> {
              motor.stopMotor(); // Or motor.setVoltage(0.0);
            })
        .build();
  }
}
