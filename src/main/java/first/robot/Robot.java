// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Seconds;

import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.datalog.DataLog;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.epilogue.Logged;

import first.robot.constants.DriveConstants;
import first.robot.constants.TunerConstants;
import first.robot.mechanisms.ArmMechanism;
import first.robot.mechanisms.ElevatorMechanism;
import first.robot.mechanisms.IntakeMechanism;
import first.robot.mechanisms.drive.DriveMechanism;
import first.robot.mechanisms.vision.Camera.Pipeline;
import first.robot.mechanisms.vision.VisionMechanism;

import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

@Logged
public class Robot extends OpModeRobot {
        // MECHANISMS
        public final DriveMechanism drivetrain = TunerConstants.createDrivetrain();
        public final VisionMechanism vision = new VisionMechanism();
        public final ElevatorMechanism elevator = new ElevatorMechanism(this);
        public final ArmMechanism arm = new ArmMechanism();
        public final IntakeMechanism intake = new IntakeMechanism();

        // Store the scheduler in a field for Epilogue to pick up and log for us
        private final Scheduler scheduler = Scheduler.getDefault();

        public static DataLog dataLog = DataLogManager.getLog();

        private final Field2d field = new Field2d();

        // CONTROLLERS
        public final CommandXboxController driveController = new CommandXboxController(0);
        public final CommandXboxController operatorController = new CommandXboxController(1);

        /**
         * Initializes the robot class and sets safe default commands for all its
         * mechanisms.
         */
        public Robot() {
                DataLogManager.start();
        }

        @Override
        public void robotPeriodic() {
                // Update vision
                drivetrain.passGlobalEstimates(vision.getGlobalFieldPoses());
                elevator.updateAll();
                // arm.updateAll();

                // Update telemetry
                Telemetry.log("RobotPose", drivetrain.estimator.getEstimatedPose());

                Pose2d currentPose = drivetrain.estimator.getEstimatedPose();

                field.setRobotPose(currentPose);
                Telemetry.log("Field", field);
                Telemetry.log("RobotPose", currentPose);

                Telemetry.log("Voltage", RobotController.getBatteryVoltage());

                // Run the scheduler to poll triggers and execute our commands.
                scheduler.run();
        }

        // HELPERS

        public Command scoreCommand(double elevatorPos, double delayOuttake, double delayStop) {
                Command elevatorMove = elevator.moveToPosition(elevatorPos);

                Command delayedOuttake = Command.sequence(
                                Command.waitFor(Seconds.of(delayOuttake)).named("Outtake Start Delay"),
                                intake.outtake()
                // Command.waitFor(Seconds.of(delayStop))
                // .named("Outtake Duration")
                // .named("Outtake Duration"),
                // intake.stop())
                ).named("Delayed Outtake");

                return Command.parallel(elevatorMove, delayedOuttake)
                                .named("Score");
        }

        public Command moveToSetpointDelayed(double elevatorPos, double armPos, double delaySeconds) {
                Command delayedArm = Command.sequence(
                                Command.waitFor(Seconds.of(delaySeconds)).named("Arm Timer"),
                                arm.moveToPosition(armPos)).named("Delayed Arm");

                return Command.parallel(elevator.moveToPosition(elevatorPos), delayedArm)
                                .named("Move to Setpoint");
        }

        public Command moveToSetpointTogether(double elevatorPos, double armPos) {
                return elevator.moveToPosition(elevatorPos)
                                .alongWith(arm.moveToPosition(armPos))
                                .named("Move to Setpoint Together");
        }

        /**
         * Runs a command only if the robot is NOT within 0.5m of any
         * of the supplied banned poses.
         *
         * @param command     command to conditionally execute
         * @param bannedPoses poses where the command is NOT allowed to run
         * @return original command or an empty command
         */
        public Command runIfNotNearPoses(Command command, Pose2d[] bannedPoses, Supplier<Pose2d> currentPoseSupplier) {
                Pose2d currentPose = currentPoseSupplier.get();

                for (Pose2d pose : bannedPoses) {
                        double distance = currentPose.getTranslation()
                                        .getDistance(pose.getTranslation());

                        if (distance <= 0.75) {
                                return Command.noRequirements(coroutine -> {
                                        System.out.println("Within 0.75m of a protected pose. Command not run.");
                                }).named("Print: Near Protected Pose");
                        }
                }

                System.out.println("Not within 0.5m of any protected pose. Running command.");
                return command;
        }

        public boolean driverIsOverriding() {
                return Math.abs(driveController.getLeftY()) > DriveConstants.TRANSLATION_DEADBAND
                                || Math.abs(driveController.getLeftX()) > DriveConstants.TRANSLATION_DEADBAND
                                || Math.abs(driveController.getRightX()) > DriveConstants.ROTATION_DEADBAND;
        }

        public Pipeline getAllianceObjectPipeline() {
                return DriverStationBackend.getAlliance()
                                .map(alliance -> alliance == Alliance.RED
                                                ? Pipeline.RED_OBJECT
                                                : Pipeline.BLUE_OBJECT)
                                .orElse(Pipeline.BLUE_OBJECT);
        }
}