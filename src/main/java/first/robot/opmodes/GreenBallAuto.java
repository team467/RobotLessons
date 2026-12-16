package first.robot.opmodes;

import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/** Autonomous: moves the green ball from the table into the green area on the floor. */
@Autonomous(name = "Green Ball Auto")
public class GreenBallAuto implements OpMode {
  // Elevator heights (meters)
  private static final double CLEAR_HEIGHT = 1.05; 
  private static final double GRAB_HEIGHT = 0.82;
  private static final double DROP_HEIGHT = 0.38;

  // Extender positions (meters)
  private static final double BALL_EXTENSION = 0.88; // reaches the ball on the table
  private static final double TARGET_EXTENSION = 0.30; // over the middle of the green area

  private final Command routine;

  public GreenBallAuto(Robot robot) {
    routine = Command.noRequirements(coroutine -> {
      // Drive up to the table
      coroutine.await(robot.drive.driveToTable());

      // Reach over the ball with the claw open
      coroutine.await(robot.elevator.moveToSetpoint(CLEAR_HEIGHT));
      coroutine.await(robot.claw.open());
      coroutine.await(robot.extender.moveToSetpoint(BALL_EXTENSION));

      // Grab it
      coroutine.await(robot.elevator.moveToSetpoint(GRAB_HEIGHT));
      coroutine.await(robot.claw.close());

      // Carry it back off the table and set it down in the green area
      coroutine.await(robot.elevator.moveToSetpoint(CLEAR_HEIGHT));
      coroutine.await(robot.extender.moveToSetpoint(TARGET_EXTENSION));
      coroutine.await(robot.elevator.moveToSetpoint(DROP_HEIGHT));
      coroutine.wait(Seconds.of(0.5));
      coroutine.await(robot.claw.open());
    }).named("Green Ball Auto");
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(routine);
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(routine);
  }
}
