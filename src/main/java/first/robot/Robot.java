// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.datalog.DataLog;
import org.wpilib.epilogue.Logged;
import first.robot.constants.TunerConstants;
import first.robot.mechanisms.ArmMechanism;
import first.robot.mechanisms.ElevatorMechanism;
import first.robot.mechanisms.IntakeMechanism;
import first.robot.mechanisms.drive.DriveMechanism;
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
  public final ElevatorMechanism elevator = new ElevatorMechanism();
  // public final ArmMechanism arm = new ArmMechanism();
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
}