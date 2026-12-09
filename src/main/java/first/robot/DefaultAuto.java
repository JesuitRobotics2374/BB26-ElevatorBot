package first.robot;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import first.robot.constants.ArmConstants;
import first.robot.constants.DriveConstants;
import first.robot.constants.ElevatorConstants;

@Autonomous
public class DefaultAuto implements OpMode {

    protected final Robot robot;

    public DefaultAuto(Robot robot) {
        this.robot = robot;

    }

    @Override
    public void start() {
        Scheduler.getDefault().schedule(robot.elevator.changePosition(15)
                .andThen(robot.arm.zeroArm())
                .andThen(robot.arm.moveToPosition(1.0))
                .andThen(robot.elevator.homingElevator())
                .andThen(robot.elevator.changePosition(25))
                .andThen(robot.drivetrain.driveToPose(() -> new Pose2d(-6.3, 0.0127, new Rotation2d(Math.PI)), 0.5, () -> false))
                .andThen(moveToSetpointDelayed(75, ArmConstants.MAX_POS, 0.2))
                .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.1, () -> false))
                .andThen(scoreCommand(50, 0.35, 0.1))
                .named("Auto Sequence Forward Score"));
    }

    private Command moveToSetpointTogether(double elevatorPos, double armPos) {
        return robot.elevator.moveToPosition(elevatorPos)
                .alongWith(robot.arm.moveToPosition(armPos))
                .named("Move to Setpoint Together");
    }

    private Command moveToSetpointDelayed(double elevatorPos, double armPos, double delaySeconds) {
        Command delayedArm = Command.sequence(
                Command.waitFor(Seconds.of(delaySeconds)).named("Arm Timer"),
                robot.arm.moveToPosition(armPos)).named("Delayed Arm");

        return Command.parallel(robot.elevator.moveToPosition(elevatorPos), delayedArm)
                .named("Move to Setpoint");
    }

    private Command scoreCommand(double elevatorPos, double delayOuttake, double delayStop) {
        Command elevator = robot.elevator.moveToPosition(elevatorPos);

        Command delayedOuttake = Command.sequence(
                Command.waitFor(Seconds.of(delayOuttake))
                        .named("Outtake Start Delay"),
                robot.intake.outtake(),
                Command.waitFor(Seconds.of(delayStop))
                        .named("Outtake Duration"),
                robot.intake.outtake()).named("Delayed Outtake");

        return Command.parallel(elevator, delayedOuttake)
                .named("Score");
    }

    @Override
    public void periodic() {

    }

}
