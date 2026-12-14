package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import java.awt.event.KeyEvent;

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

    // Left and Right bindings for extender movements.
    keys.key(KeyEvent.VK_LEFT).whileTrue(robot.extender.in());
    keys.key(KeyEvent.VK_RIGHT).whileTrue(robot.extender.out());

    // Up and down elevator
    keys.key(KeyEvent.VK_UP).whileTrue(robot.elevator.up());
    keys.key(KeyEvent.VK_DOWN).whileTrue(robot.elevator.down());

    // Move to 
    keys.key(KeyEvent.VK_P).onTrue(robot.extender.moveToSetpoint(0.7));
    keys.key(KeyEvent.VK_O).onTrue(robot.extender.moveToSetpoint(0.3));

    keys.key(KeyEvent.VK_I).onTrue(robot.elevator.moveToSetpoint(1.0));
    keys.key(KeyEvent.VK_U).onTrue(robot.elevator.moveToSetpoint(0.4));

    // Claw: Q opens it, E closes it (grabs the ball if it's between the fingers).
    keys.key(KeyEvent.VK_Q).onTrue(robot.claw.open());
    keys.key(KeyEvent.VK_E).onTrue(robot.claw.close());
  }
}
