package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Autonomous;
import java.awt.event.KeyEvent;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;


@Autonomous(name = "Autonomous: Score Both Balls")
public class ScoreBothBalls implements OpMode {
    private final Robot robot;

    public ScoreBothBalls(Robot robot) {
        this.robot = robot;
    }

    private Command run() {
        return Command.noRequirements(coroutine -> {

            coroutine.await(robot.drive.driveTo(1.0));

        }).named("Drive And Score Ball");
    }

    @Override
    public void start() {
        Scheduler.getDefault().schedule(run());
    }
}
