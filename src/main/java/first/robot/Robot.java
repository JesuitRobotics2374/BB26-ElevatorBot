// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.*;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.epilogue.Logged;
import first.robot.constants.TunerConstants;
import first.robot.mechanisms.drive.DriveMechanism;
import first.robot.mechanisms.vision.VisionMechanism;

import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.telemetry.Telemetry;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

@Logged
public class Robot extends OpModeRobot {
  // MECHANISMS
  public final DriveMechanism drivetrain = TunerConstants.createDrivetrain();
  public final VisionMechanism vision = new VisionMechanism();

  // DRIVE CONSTANTS
  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MAX_SPEED * 0.1).withRotationalDeadband(MAX_ANGULAR_RATE * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

  public static final double MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  public static final double MAX_ANGULAR_RATE = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

  // Store the scheduler in a field for Epilogue to pick up and log for us
  private final Scheduler scheduler = Scheduler.getDefault();

  // CONTROLLERS
  public final CommandXboxController driveController = new CommandXboxController(0);

  // TRIGGERS
  private final Trigger viewTrigger = new Trigger(driveController.view());
  private final Trigger bTrigger = new Trigger(driveController.b());

  /** Initializes the robot class and sets safe default commands for all its mechanisms. */
  public Robot() {
    setDefaultCommands();
    configureButtonBindings();
  }

  public void setDefaultCommands() {
    drivetrain.setDefaultCommand(drivetrain.applyRequest(() -> {
                    double driverVelocityX = driveController.getLeftY();
                    double driverVelocityY = driveController.getLeftX();
                    double driverRotationalRate = -driveController.getRightX();

                    double axisSlow = 1 - Math.abs(0.5 * (driveController.getRightTrigger()));

                    return drive
                            .withVelocityX(-driverVelocityX * axisSlow)
                            .withVelocityY(-driverVelocityY * axisSlow)
                            .withRotationalRate(driverRotationalRate * axisSlow);
                }));
  }

  public void configureButtonBindings() {
    viewTrigger.onTrue(drivetrain.seedFieldCentricCommand());
    Pose2d pose = new Pose2d(4, 0.6, new Rotation2d(0));
    bTrigger.onTrue(drivetrain.driveToPose(pose));
  }

  @Override
  public void robotPeriodic() {
    // Update vision
    drivetrain.passGlobalEstimates(vision.getGlobalFieldPoses());

    // Update telemetry
    Telemetry.log("RobotPose", drivetrain.estimator.getEstimatedPose());
    Telemetry.log("RobotVel", drivetrain.getChassisVelocity());

    // Telemetry.log("Voltage", RobotController.getBatteryVoltage());
    
    // Run the scheduler to poll triggers and execute our commands.
    scheduler.run();
  }
}