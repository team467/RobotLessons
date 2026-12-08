package first.robot.opmodes;

import first.robot.Robot;
import first.robot.subsystems.claw.ClawConstants;
import first.robot.subsystems.claw.Claw;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import static org.wpilib.units.Units.Meters;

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
    // Drive the robot left and right with the B and C keys.
    keys.key(KeyEvent.VK_B).whileTrue(robot.extender.in());
    keys.key(KeyEvent.VK_C).whileTrue(robot.extender.out());
    // Drive the robot up and down with the G and H keys.
    keys.key(KeyEvent.VK_G).whileTrue(robot.elevator.up());
    keys.key(KeyEvent.VK_H).whileTrue(robot.elevator.down());
    keys.key(KeyEvent.VK_Q).whileTrue(robot.claw.open());
    keys.key(KeyEvent.VK_W).whileTrue(robot.claw.close());
    keys.key(KeyEvent.VK_P).onTrue(robot.extender.moveToSetpoint(Meters.of(0.7)));
    keys.key(KeyEvent.VK_O).onTrue(robot.extender.moveToSetpoint(Meters.of(0.3)));
    keys.key(KeyEvent.VK_L).onTrue(robot.elevator.moveToSetpoint(Meters.of(1.2)));
    keys.key(KeyEvent.VK_K).onTrue(robot.elevator.moveToSetpoint(Meters.of(0.25)));
  }
}
