package first.robot.robotAutos;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;
import org.wpilib.units.measure.Time;

import first.robot.Robot;
import first.robot.constants.ArmConstants;
import first.robot.constants.DriveConstants;
import first.robot.constants.ElevatorConstants;

@Autonomous
public class CenterAuto implements OpMode {

    protected final Robot robot;

    public CenterAuto(Robot robot) {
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
        Pose2d mainPose = DriverStationBackend.getAlliance().get() == Alliance.RED ? DriveConstants.redCenterStartPose
                : DriveConstants.blueCenterStartPose;

        Scheduler.getDefault().schedule(robot.elevator.setElevatorPos(25)
                .andThen(robot.arm.zeroArm())
                .andThen(robot.arm.moveToPosition(1.0))
                .andThen(robot.drivetrain.driveToPose(() -> mainPose,
                        0.25, () -> false, false, 0))
                .andThen(robot.moveToSetpointDelayed(75, ArmConstants.MAX_POS, 0.2)
                        .withTimeout(Time.ofBaseUnits(2.5, Seconds)))
                .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.1, () -> false, false, 0))
                .andThen(robot.scoreCommand(ElevatorConstants.SCORE_HEIGHT, 0.35, 0.5))
                .andThen(robot.drivetrain.driveToNearestPose(DriveConstants.fastPoses, 0.1, () -> false, false, 0))
                .named("Center Auto Sequence"));
    }

    @Override
    public void periodic() {

    }

}
