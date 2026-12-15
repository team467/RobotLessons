package first.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;
import org.wpilib.units.Units;

import first.robot.Robot;

    @Autonomous(name = "Move To Pickup")
public class MoveToPickup implements OpMode {
    private final Robot robot;

    public MoveToPickup(Robot robot) {
        this.robot = robot;
    }

    private Command run() {
        return (Command) Command.noRequirements(coroutine -> {

            coroutine.awaitAll(
                robot.extender.moveToSetpoint(0.9),
                robot.claw.open().withTimeout(Units.Seconds.of(2.0))
            );
            coroutine.await(robot.claw.close().withTimeout(Units.Seconds.of(1.0)));
            coroutine.awaitAny(
                robot.elevator.moveToSetpoint(0.5),
                robot.drive.driveTo(1.4)
            );
            coroutine.await(robot.claw.open().withTimeout(Units.Seconds.of(1.5)));
            
        }).named("Drive And Score Ball");
    }

    @Override
    public void start() {
        Scheduler.getDefault().schedule(run());
    }
}
