package first.robot.opmodes;

import first.robot.Robot;
import first.robot.subsystems.extender.Extender;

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

    keys.key(KeyEvent.VK_RIGHT).whileTrue(robot.extender.out());
    keys.key(KeyEvent.VK_LEFT).whileTrue(robot.extender.in());

    keys.key(KeyEvent.VK_P).onTrue(robot.extender.moveToSetpoint(0.7));
    keys.key(KeyEvent.VK_O).onTrue(robot.extender.moveToSetpoint(0.3));

    keys.key(KeyEvent.VK_UP).whileTrue(robot.elevator.up());
    keys.key(KeyEvent.VK_DOWN).whileTrue(robot.elevator.down());

    keys.key(KeyEvent.VK_Z).whileTrue(robot.claw.open());
    keys.key(KeyEvent.VK_X).whileTrue(robot.claw.close());

    keys.key(KeyEvent.VK_J).onTrue(robot.claw.moveToAngle(60.0));
    keys.key(KeyEvent.VK_K).onTrue(robot.claw.moveToAngle(0.0));  
  }
  
}
