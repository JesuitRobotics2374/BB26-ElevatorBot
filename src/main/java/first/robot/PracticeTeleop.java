package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import first.robot.constants.ArmConstants;
import first.robot.constants.DriveConstants;
import first.robot.constants.ElevatorConstants;

@Teleop
public class PracticeTeleop implements OpMode {

        protected final Robot robot;

        public PracticeTeleop(Robot robot) {
                this.robot = robot;

                setDefaultCommands();
                configureDefaultBindings();
        }

        @Override
        public void start() {
                Scheduler.getDefault().schedule(robot.elevator.changePosition(15)
                                .andThen(robot.arm.zeroArm())
                                .andThen(robot.arm.moveToPosition(ArmConstants.MIN_POS))
                                .andThen(robot.elevator.homingElevator())
                                .andThen(robot.elevator.changePosition(25))
                                .named("Initial Homing"));

                Scheduler.getDefault()
                                .schedule(robot.vision.setCameraPipeline(1, () -> robot.getAllianceObjectPipeline()));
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
                                        .withRotationalRate(driverRotationalRate * DriveConstants.MAX_ANGULAR_RATE
                                                        * attenuation);
                }));

                robot.elevator.setDefaultCommand(robot.elevator.holdAtPosition());
                // robot.arm.setDefaultCommand(robot.arm.holdPosition());
                robot.intake.setDefaultCommand(robot.intake.holdIntake());
        }

        protected final void configureDefaultBindings() {
                // Reset field-centric heading
                robot.driveController.view().onTrue(robot.drivetrain.seedFieldCentricCommand());

                robot.driveController.leftTrigger()
                                .onTrue(robot.drivetrain.driveToNearestPose(DriveConstants.fastPoses, 0.5,
                                                () -> robot.driverIsOverriding(), false, 0));

                robot.driveController.leftBumper()
                                .onTrue(robot.drivetrain.driveToNearestPose(DriveConstants.slowPoses, 0.25,
                                                () -> robot.driverIsOverriding(), false, 0));

                robot.driveController.rightBumper().onTrue(robot.drivetrain.driveToPose(
                                () -> robot.vision.getNearestObjectGlobalPose(
                                                robot.drivetrain.estimator.getEstimatedPose()),
                                0.25,
                                () -> robot.driverIsOverriding(), true, 0.4));

                robot.operatorController.dpadUp()
                                .onTrue(robot.moveToSetpointDelayed(ElevatorConstants.MAX_HEIGHT, ArmConstants.MAX_POS,
                                                0.3));

                robot.operatorController.dpadRight().onTrue(robot.moveToSetpointDelayed(25, ArmConstants.MIN_POS, 0.2));

                // robot.operatorController.dpadDown().onTrue(robot.runIfNotNearPoses(
                //                 robot.moveToSetpointTogether(
                //                                 ElevatorConstants.MIN_HEIGHT,
                //                                 ArmConstants.MAX_POS),
                //                 robot.allTags,
                //                 () -> robot.drivetrain.estimator.getEstimatedPose(),
                //                 DriveConstants.BANNED_POSE_DISTANCE_THRESHOLD));

                 robot.operatorController.dpadDown().onTrue(robot.moveToSetpointTogether(
                                                ElevatorConstants.MIN_HEIGHT,
                                                ArmConstants.MAX_POS)
                               );

                robot.operatorController.dpadLeft().onTrue(robot.scoreCommand(50, 0.35, 1));

                robot.operatorController.view().onTrue(robot.elevator.homingElevator());
                robot.operatorController.menu().onTrue(robot.arm.zeroArm());

                robot.operatorController.a().onTrue(robot.intake.intake());
                robot.operatorController.x().onTrue(robot.intake.outtake());

                robot.operatorController.rightBumper()
                                .whileTrue(robot.elevator.moveWithVoltage(ElevatorConstants.ELEVATOR_MANUAL_VOLTAGE));
                robot.operatorController.leftBumper()
                                .whileTrue(robot.elevator.moveWithVoltage(-ElevatorConstants.ELEVATOR_MANUAL_VOLTAGE));

                robot.operatorController.leftTrigger().onTrue(robot.arm.changePosition(-1.0));
                robot.operatorController.rightTrigger().onTrue(robot.arm.changePosition(1.0));
        }

        @Override
        public void periodic() {

        }

}
