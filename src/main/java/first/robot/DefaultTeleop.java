package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import first.robot.constants.ArmConstants;
import first.robot.constants.DriveConstants;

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
        Scheduler.getDefault().schedule(robot.elevator.changePosition(15)
            .andThen(robot.arm.zeroArm())
            .andThen(robot.arm.moveToPosition(1.0))
            .andThen(robot.elevator.homingElevator())
            .andThen(robot.elevator.changePosition(25))
            .named("Initial Homing"));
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
    }

    protected final void configureDefaultBindings() {
        // Reset field-centric heading
        robot.driveController.view().onTrue(robot.drivetrain.seedFieldCentricCommand());

        // // Drive to a test pose
        Pose2d pose = new Pose2d(4, 0.6, new Rotation2d(0));

        robot.driveController.b().onTrue(robot.drivetrain.driveToPose(pose));

        robot.operatorController.dpadUp().onTrue(robot.elevator.moveToPosition(75)
            .alongWith(robot.arm.moveToPosition(ArmConstants.MAX_POS))
            .named("Scoring Position"));

        robot.operatorController.dpadRight().onTrue(robot.elevator.moveToPosition(25)
            .alongWith(robot.arm.moveToPosition(ArmConstants.MIN_POS))
            .named("Driving Position")); 

        robot.operatorController.dpadDown().onTrue(robot.elevator.moveToPosition(0)
            .alongWith(robot.arm.moveToPosition(ArmConstants.MAX_POS))
            .named("Intake Position")); 

        robot.operatorController.rightBumper().onTrue(robot.elevator.changePosition(10));
        robot.operatorController.leftBumper().onTrue(robot.elevator.changePosition(-10.0));

        robot.operatorController.view().onTrue(robot.elevator.homingElevator());

        robot.operatorController.a().onTrue(robot.intake.intake());
        robot.operatorController.x().onTrue(robot.intake.outtake());
        robot.operatorController.b().onTrue(robot.arm.zeroArm());
        robot.operatorController.leftTrigger().onTrue(robot.arm.changePosition(-1.0));
        robot.operatorController.rightTrigger().onTrue(robot.arm.changePosition(1.0));

        robot.operatorController.dpadLeft().onTrue(robot.arm.moveToPosition(ArmConstants.MIN_POS));
        // robot.operatorController.dpadDown()
                // .onTrue(robot.arm.moveToPosition(((ArmConstants.MAX_POS + ArmConstants.MIN_POS) / 2)));

    }

    @Override
    public void periodic() {

    }

}
