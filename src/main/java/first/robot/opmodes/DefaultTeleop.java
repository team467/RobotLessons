package first.robot.opmodes;

import java.awt.event.KeyEvent;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import first.robot.Robot;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.extender.ExtenderConstants;
import first.robot.subsystems.claw.ClawConstants;

/**
 * Driver control.
 * 
 * This class binds Controller and Keyboard presses to commands.
 */
@Teleop(name = "Teleop")
public class DefaultTeleop implements OpMode {
  public DefaultTeleop(Robot robot) {
    var keys = robot.keyboard;

    // Drive the robot forward and backward with the D and A keys.
    keys.key(KeyEvent.VK_D).whileTrue(robot.drive.forward());
    keys.key(KeyEvent.VK_A).whileTrue(robot.drive.backward());
    keys.key(KeyEvent.VK_LEFT).whileTrue(robot.extender.in());
    keys.key(KeyEvent.VK_RIGHT).whileTrue(robot.extender.out());
    keys.key(KeyEvent.VK_UP).whileTrue(robot.elevator.up());
    keys.key(KeyEvent.VK_DOWN).whileTrue(robot.elevator.down());
    keys.key(KeyEvent.VK_W).whileTrue(robot.claw.open());
    keys.key(KeyEvent.VK_S).whileTrue(robot.claw.close());
    keys.key(KeyEvent.VK_P).onTrue(robot.extender.moveToSetpoint(ExtenderConstants.EXTENDER_SETPOINT_P));
    keys.key(KeyEvent.VK_O).onTrue(robot.extender.moveToSetpoint(ExtenderConstants.EXTENDER_SETPOINT_O));
    keys.key(KeyEvent.VK_K).onTrue(robot.elevator.moveToSetpoint(ElevatorConstants.ELEVATOR_SETPOINT_K));
    keys.key(KeyEvent.VK_L).onTrue(robot.elevator.moveToSetpoint(ElevatorConstants.ELEVATOR_SETPOINT_L));
    keys.key(KeyEvent.VK_N).onTrue(robot.claw.moveToSetpoint(ClawConstants.CLAW_SETPOINT_N));
    keys.key(KeyEvent.VK_M).onTrue(robot.claw.moveToSetpoint(ClawConstants.CLAW_SETPOINT_M));

  }
}