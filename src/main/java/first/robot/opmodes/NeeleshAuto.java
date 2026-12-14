package first.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import first.robot.Robot;

import org.wpilib.opmode.Teleop;
import java.awt.event.KeyEvent;


@Autonomous(name = "My Auto")
public class NeeleshAuto implements OpMode {
    private final Robot robot;

    public NeeleshAuto(Robot robot) {
        this.robot = robot;
    }

    private Command run() {
        return Command.noRequirements(coroutine -> {

            System.out.println("extend the arm");
            coroutine.await(robot.extender.moveToSetpoint(0.88));
            System.out.println("open the claw");
            coroutine.await(robot.claw.moveToAngle(1.04));
            System.out.println("move the arm down");
            coroutine.await(robot.elevator.moveToSetpoint(0.31));
            System.out.println("close the arm");
            coroutine.await(robot.claw.moveToAngle(0.64));

        }).named("Move And Grab Ball");
    }



    @Override
    public void start() {
        Scheduler.getDefault().schedule(run());
    }
}
