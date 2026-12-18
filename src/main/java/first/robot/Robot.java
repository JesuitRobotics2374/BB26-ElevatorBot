// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Seconds;

import java.io.IOException;
import java.nio.file.Path;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.datalog.DataLog;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.epilogue.Logged;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;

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
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Filesystem;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

@Logged
public class Robot extends OpModeRobot {
        // MECHANISMS
        public final DriveMechanism drivetrain = TunerConstants.createDrivetrain();
        public final VisionMechanism vision = new VisionMechanism();
        public final ElevatorMechanism elevator = new ElevatorMechanism();
        public final ArmMechanism arm = new ArmMechanism();
        public final IntakeMechanism intake = new IntakeMechanism();

        // Store the scheduler in a field for Epilogue to pick up and log for us
        private final Scheduler scheduler = Scheduler.getDefault();

        public static DataLog dataLog = DataLogManager.getLog();

        private final Field2d field = new Field2d();

        private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
                        .getStructTopic("RobotPose", Pose2d.struct)
                        .publish();

        // CONTROLLERS
        public final CommandXboxController driveController = new CommandXboxController(0);
        public final CommandXboxController operatorController = new CommandXboxController(1);

        public Pose2d[] allTags;

        public int numScored;

        /**
         * Initializes the robot class and sets safe default commands for all its
         * mechanisms.
         */
        public Robot() {
                DataLogManager.start();

                try {
                        Path fieldPath = Filesystem.getDeployDirectory()
                                        .toPath()
                                        .resolve("Bunnybots-2026.json");

                        Field fieldFile = Field.loadFromFile(fieldPath);

                        if (fieldFile == null) {
                                throw new IOException("Field layout is null after loading from file.");
                        }
                        if (fieldFile.getTags().isEmpty()) {
                                throw new IOException("Field layout has no AprilTags after loading from file.");
                        }

                        allTags = new Pose2d[fieldFile.getTags().size()];
                        int i = 0;

                        for (FieldTag tag : fieldFile.getTags()) {
                                allTags[i++] = tag.getPose().toPose2d();
                        }

                } catch (IOException e) {
                        System.err.println("Failed to load field layout.");
                        e.printStackTrace();

                        allTags = null;
                }

                numScored = 0;
        }

        /** Runs periodic drivetrain, elevator, telemetry, and scheduler updates. */
        @Override
        public void robotPeriodic() {
                drivetrain.passGlobalEstimates(vision.getGlobalFieldPoses());
                elevator.updateAll();
                arm.updateAll();
                intake.updateAll();

                Pose2d currentPose = drivetrain.estimator.getEstimatedPose();

                Telemetry.log("RobotPose", currentPose);
                posePublisher.set(currentPose);
                field.setRobotPose(currentPose);

                Telemetry.log("Voltage", RobotController.getBatteryVoltage());

                Telemetry.log("Elevator Position", String.format("%.2f", elevator.getElevatorPos()));
                Telemetry.log("Elevator Target Position", String.format("%.2f", elevator.getTargetPos()));

                Telemetry.log("Arm Position", String.format("%.2f", arm.getCurrentPosition()));

                Telemetry.log("Intake Running", intake.isRunning());

                Telemetry.log("Num Scored", numScored);

                Telemetry.log("Time", DriverStationBackend.getMatchTime());

                // Run the scheduler to poll triggers and execute our commands.
                scheduler.run();
        }

        // HELPERS

        /**
         * Creates a parallel score command that moves the elevator and begins delayed
         * outtake.
         *
         * @param elevatorPos  target elevator position
         * @param delayOuttake seconds to wait before toggling outtake
         * @param delayStop    seconds reserved for stopping outtake, currently unused
         * @return parallel elevator and delayed-outtake command
         */
        public Command scoreCommand(double elevatorPos, double delayOuttake, double delayStop) {
                Command elevatorMove = elevator.moveToPosition(elevatorPos);

                Command delayedOuttake = Command.sequence(
                                Command.waitFor(Seconds.of(delayOuttake)).named("Outtake Start Delay"),
                                intake.outtake()).named("Delayed Outtake");

                return Command.parallel(elevatorMove, delayedOuttake)
                                .named("Score Command");
        }

        /**
         * Creates a delayed arm move alongside an elevator move.
         *
         * @param elevatorPos  target elevator position
         * @param armPos       target arm position
         * @param delaySeconds seconds to wait before moving the arm
         * @return parallel elevator and delayed-arm command
         */
        public Command moveToSetpointDelayed(double elevatorPos, double armPos, double delaySeconds) {
                Command delayedArm = Command.sequence(
                                Command.waitFor(Seconds.of(delaySeconds)).named("Arm Timer"),
                                arm.moveToPosition(armPos)).named("Delayed Arm");

                return Command.parallel(elevator.moveToPosition(elevatorPos), delayedArm)
                                .named("Move to Setpoint Delayed");
        }

        /**
         * Creates a command that moves the elevator and arm to positions together.
         *
         * @param elevatorPos target elevator position
         * @param armPos      target arm position
         * @return parallel elevator and arm command
         */
        public Command moveToSetpointTogether(double elevatorPos, double armPos) {
                return elevator.moveToPosition(elevatorPos)
                                .alongWith(arm.moveToPosition(armPos))
                                .named("Move to Setpoint Together");
        }

        /**
         * Returns a command only if the robot is NOT within the specified distance of
         * any
         * supplied banned pose.
         *
         * @param command             command to conditionally execute
         * @param bannedPoses         poses where the command is not allowed to run
         * @param currentPoseSupplier supplier for the robot's current pose
         * @param distanceThreshold   maximum distance to consider a pose "near"
         * @return original command, or an informational no-requirement command
         */
        public Command runIfNotNearPoses(Command command, Pose2d[] bannedPoses, Supplier<Pose2d> currentPoseSupplier,
                        double distanceThreshold) {
                return Command.noRequirements(coroutine -> {
                        Pose2d currentPose = currentPoseSupplier.get();

                        boolean nearProtectedPose = false;

                        for (Pose2d pose : bannedPoses) {
                                double distance = currentPose.getTranslation()
                                                .getDistance(pose.getTranslation());

                                if (distance <= distanceThreshold) {
                                        nearProtectedPose = true;
                                        break;
                                }
                        }

                        if (nearProtectedPose) {
                                System.out.println("Within " + distanceThreshold
                                                + " of a protected pose. Command not run.");
                        } else {
                                Scheduler.getDefault().schedule(
                                                command);
                        }
                }).named("Run If Not Near Poses");
        }

        /**
         * Returns whether the driver is applying enough joystick input to override
         * automation.
         */
        public boolean driverIsOverriding() {
                return Math.abs(driveController.getLeftY()) > DriveConstants.TRANSLATION_DEADBAND
                                || Math.abs(driveController.getLeftX()) > DriveConstants.TRANSLATION_DEADBAND
                                || Math.abs(driveController.getRightX()) > DriveConstants.ROTATION_DEADBAND;
        }

        /** Returns the alliance-specific object-detection pipeline. */
        public Pipeline getAllianceObjectPipeline() {
                return DriverStationBackend.getAlliance()
                                .map(alliance -> alliance == Alliance.RED
                                                ? Pipeline.RED_OBJECT
                                                : Pipeline.BLUE_OBJECT)
                                .orElse(Pipeline.BLUE_OBJECT);
        }

        public void increaseNumScored() {
                numScored++;
        }
}