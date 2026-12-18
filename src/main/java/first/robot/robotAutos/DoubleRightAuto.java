package first.robot.robotAutos;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import first.robot.Robot;
import first.robot.constants.ArmConstants;
import first.robot.constants.DriveConstants;
import first.robot.constants.ElevatorConstants;

@Autonomous
public class DoubleRightAuto implements OpMode {

    protected final Robot robot;

    public DoubleRightAuto(Robot robot) {
        this.robot = robot;

        setDefaultCommands();
    }

    protected final void setDefaultCommands() {
        robot.elevator.setTargetPos(25);

        robot.elevator.setDefaultCommand(robot.elevator.holdAtPosition());
        robot.arm.setDefaultCommand(robot.arm.holdPosition());
        robot.intake.setDefaultCommand(robot.intake.holdIntake());
    }

    @Override
    public void start() {
        Pose2d mainPose = DriverStationBackend.getAlliance().get() == Alliance.RED ? DriveConstants.redRightStartPose
                : DriveConstants.blueRightStartPose;

        Pose2d secondPose = DriverStationBackend.getAlliance().get() == Alliance.RED ? DriveConstants.redRightSecondPose
                : DriveConstants.blueRightSecondPose;

        Scheduler.getDefault().schedule(robot.elevator.setElevatorPos(25)
                .andThen(Command.parallel(
                        Command.sequence(robot.arm.zeroArm(), robot.arm.moveToPosition(1.0)).named("Zero Arm"),
                        robot.drivetrain.driveToPose(() -> mainPose,
                                0.2, () -> false, false, 0))
                        .named("Zero and Move"))
                .andThen(robot.moveToSetpointDelayed(75, ArmConstants.MAX_POS, 0.2))
                .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.2, () -> false, false, 0))
                .andThen(robot.scoreCommand(ElevatorConstants.SCORE_HEIGHT, 0.35, 0.5))
                .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.fastPoses, 0.3, () -> false, false, 0))
                .andThen(robot.intake.stop())
                .andThen(Command.parallel(
                        robot.moveToSetpointTogether(
                                ElevatorConstants.MIN_HEIGHT,
                                ArmConstants.MAX_POS),
                        robot.drivetrain.driveToPose(() -> secondPose,
                                0.2, () -> false, false, 0))
                        .named("Move to Pickup Position"))
                .andThen(robot.drivetrain.driveToPose(() -> secondPose, 0.2, () -> false, false, 0))
                .andThen(robot.intake.intake())
                .andThen(robot.drivetrain.driveToPose(
                        () -> robot.vision.getNearestObjectGlobalPose(
                                robot.drivetrain.estimator.getEstimatedPose()),
                        0.35,
                        () -> robot.driverIsOverriding(), true, 0.3))
                .andThen(robot.drivetrain.driveToPose(() -> mainPose,
                        0.3, () -> false, false, 0))
                .andThen(robot.moveToSetpointDelayed(75, ArmConstants.MAX_POS, 0.2))
                .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.2, () -> false, false, 0))
                .andThen(robot.scoreCommand(ElevatorConstants.SCORE_HEIGHT, 0.35, 0.5))
                .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.fastPoses, 0.3, () -> false, false, 0))
                .named("Double Right Auto Sequence"));
    }

    @Override
    public void periodic() {

    }

}
