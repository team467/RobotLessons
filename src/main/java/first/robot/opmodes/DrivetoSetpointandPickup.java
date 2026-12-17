package first.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import first.robot.Robot;
import first.robot.subsystems.claw.ClawConstants;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.extender.ExtenderConstants;


@Autonomous(name = "Drive to Setpoint and Pickup", group = "Autonomous")
public class DrivetoSetpointandPickup implements OpMode {
    private final Robot robot;

    public DrivetoSetpointandPickup(Robot robot) {
        this.robot = robot;
    }

    private Command run() {
        return Command.noRequirements(coroutine -> {
            //coroutine.awaitAll(
               // robot.drive.driveTo(0.48),
                //robot.claw.moveToSetpoint(ClawConstants.CLAW_MAX_POSITION)
          //  );
            coroutine.await(robot.drive.driveTo(1.89));
            coroutine.await(robot.claw.moveToSetpoint(ClawConstants.CLAW_MAX_POSITION));
            coroutine.await(robot.elevator.moveToSetpoint(ElevatorConstants.ELEVATOR_SETPOINT_GRAB));
            coroutine.await(robot.extender.moveToSetpoint(ExtenderConstants.EXTENDER_GRAB));
            coroutine.await(robot.elevator.moveToSetpoint(ElevatorConstants.ELEVATOR_GRAB_TWO));
            coroutine.await(robot.claw.moveToSetpoint(ClawConstants.CLAW_GRAB));
            coroutine.await(robot.extender.moveToSetpoint(ExtenderConstants.EXTENDER_GRAB_TWO));
            coroutine.await(robot.elevator.moveToSetpoint(ElevatorConstants.ELEVATOR_SETPOINT_L));
            coroutine.await(robot.claw.moveToSetpoint(ClawConstants.CLAW_MAX_POSITION));



        }) .named("Drive to Setpoint and Pickup");
    }

    @Override
    public void start() {
        Scheduler.getDefault().schedule(run());
    }
}
