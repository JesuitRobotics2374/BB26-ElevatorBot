package first.robot;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import first.robot.constants.ArmConstants;
import first.robot.constants.DriveConstants;
import first.robot.constants.ElevatorConstants;

@Teleop
public class DefaultTeleop implements OpMode {

    protected final Robot robot;

    public DefaultTeleop(Robot robot) {
        this.robot = robot;

        setDefaultCommands();
        configureDefaultBindings();
    }

    @Override
    public void start() {
        // Scheduler.getDefault().schedule(robot.elevator.changePosition(15)
        //         .andThen(robot.arm.zeroArm())
        //         .andThen(robot.arm.moveToPosition(1.0))
        //         .andThen(robot.elevator.homingElevator())
        //         .andThen(robot.elevator.changePosition(25))
        //         .named("Initial Homing"));
    }

    protected final void setDefaultCommands() {
        robot.drivetrain.setDefaultCommand(robot.drivetrain.applyRequest(() -> {
            double driverVelocityX = robot.driveController.getLeftY();
            double driverVelocityY = robot.driveController.getLeftX();
            double driverRotationalRate = -robot.driveController.getRightX();

            double attenuation = 1 - Math.abs(0.85 * (robot.driveController.getRightTrigger()));

            return DriveConstants.DRIVE_REQUEST
                    .withVelocityX(-driverVelocityX * DriveConstants.MAX_SPEED * attenuation)
                    .withVelocityY(-driverVelocityY * DriveConstants.MAX_SPEED * attenuation)
                    .withRotationalRate(driverRotationalRate * DriveConstants.MAX_ANGULAR_RATE * attenuation);
        }));

        robot.elevator.setDefaultCommand(robot.elevator.holdAtPosition());
        // robot.arm.setDefaultCommand(robot.arm.holdPosition());
        robot.intake.setDefaultCommand(robot.intake.holdIntake());
    }

    protected final void configureDefaultBindings() {
        // Reset field-centric heading
        robot.driveController.view().onTrue(robot.drivetrain.seedFieldCentricCommand());

        // // Drive to a test pose

        robot.driveController.leftBumper().onTrue(robot.drivetrain.driveToNearestPose(DriveConstants.fastPoses, 0.5, this::driverIsOverriding));
        robot.driveController.rightBumper().onTrue(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.25, this::driverIsOverriding));

        // robot.operatorController.dpadUp()
        //         .onTrue(moveToSetpointDelayed(ElevatorConstants.MAX_HEIGHT, ArmConstants.MAX_POS, 0.3));

        // robot.operatorController.dpadRight().onTrue(moveToSetpointDelayed(25, ArmConstants.MIN_POS, 0.2));

        // robot.operatorController.dpadDown()
        //         .onTrue(moveToSetpointTogether(ElevatorConstants.MIN_HEIGHT, ArmConstants.MAX_POS));

        robot.operatorController.dpadLeft().onTrue(scoreCommand(50, 0.35, 0.1));

        robot.operatorController.view().onTrue(robot.elevator.homingElevator());
        // robot.operatorController.menu().onTrue(robot.arm.zeroArm());

        robot.operatorController.a().onTrue(robot.intake.intake());
        robot.operatorController.x().onTrue(robot.intake.outtake());

        robot.operatorController.rightBumper().onTrue(robot.elevator.changePosition(10));
        robot.operatorController.leftBumper().onTrue(robot.elevator.changePosition(-10.0));

        // robot.operatorController.leftTrigger().onTrue(robot.arm.changePosition(-1.0));
        // robot.operatorController.rightTrigger().onTrue(robot.arm.changePosition(1.0));
    }

//     private Command moveToSetpointTogether(double elevatorPos, double armPos) {
//         return robot.elevator.moveToPosition(elevatorPos)
//                 .alongWith(robot.arm.moveToPosition(armPos))
//                 .named("Move to Setpoint Together");
//     }

//     private Command moveToSetpointDelayed(double elevatorPos, double armPos, double delaySeconds) {
//         Command delayedArm = Command.sequence(
//                 Command.waitFor(Seconds.of(delaySeconds)).named("Arm Timer"),
//                 robot.arm.moveToPosition(armPos)).named("Delayed Arm");

//         return Command.parallel(robot.elevator.moveToPosition(elevatorPos), delayedArm)
//                 .named("Move to Setpoint");
//     }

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

    private boolean driverIsOverriding() {
        return Math.abs(robot.driveController.getLeftY()) > DriveConstants.TRANSLATION_DEADBAND
                || Math.abs(robot.driveController.getLeftX()) > DriveConstants.TRANSLATION_DEADBAND
                || Math.abs(robot.driveController.getRightX()) > DriveConstants.ROTATION_DEADBAND;
    }

    @Override
    public void periodic() {

    }

}
