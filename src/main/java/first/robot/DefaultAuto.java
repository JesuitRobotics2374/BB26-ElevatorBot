package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;
import first.robot.constants.ArmConstants;
import first.robot.constants.DriveConstants;
import first.robot.constants.ElevatorConstants;

@Autonomous
public class DefaultAuto implements OpMode {

    protected final Robot robot;

    public DefaultAuto(Robot robot) {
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
        // Scheduler.getDefault().schedule(robot.elevator.changePosition(15)
        //         .andThen(robot.arm.zeroArm())
        //         .andThen(robot.arm.moveToPosition(ArmConstants.MAX_POS))
        //         .andThen(robot.elevator.homingElevator())
        //         .andThen(robot.elevator.changePosition(25))
        //         .andThen(robot.drivetrain.driveToPose(() -> new Pose2d(-6.3, 0.0127, new Rotation2d(Math.PI)), 0.5, () -> false))
        //         .andThen(robot.moveToSetpointDelayed(75, ArmConstants.MAX_POS, 0.2))
        //         .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.1, () -> false))
        //         .andThen(robot.scoreCommand(50, 0.35, 0.1))
        //         .named("Auto Sequence Forward Score"));

        Scheduler.getDefault().schedule(robot.elevator.setElevatorPos(25)
                        .andThen(robot.arm.zeroArm())
                        .andThen(robot.arm.moveToPosition(1.0))
                        .andThen(robot.drivetrain.driveToPose(() -> new Pose2d(-6.3, 0.0127, new Rotation2d(Math.PI)),
                                        0.25, () -> false))
                        .andThen(robot.moveToSetpointDelayed(75, ArmConstants.MAX_POS, 0.2))
                        .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.1, () -> false))
                        .andThen(robot.scoreCommand(ElevatorConstants.SCORE_HEIGHT, 0.35, 0.5))
                        // .andThen(robot.intake.stop())
                        .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.fastPoses, 0.1, () -> false))
                        .named("Auto Sequence Forward Score"));
    }

    @Override
    public void periodic() {

    }

}
