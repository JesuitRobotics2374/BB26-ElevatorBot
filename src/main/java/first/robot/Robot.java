// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.datalog.DataLog;
import org.wpilib.framework.OpModeRobot;
import first.robot.constants.DriverConstants;
import first.robot.mechanisms.ElevatorMechanism;
import org.wpilib.system.DataLogManager;

import first.robot.mechanisms.ExampleMechanism;


public class Robot extends OpModeRobot {
  final ExampleMechanism exampleMechanism = new ExampleMechanism();

  final ElevatorMechanism ElevatorMechanism = new ElevatorMechanism();
  final CommandGamepad exampleController =
      new CommandGamepad(DriverConstants.DRIVER_CONTROLLER_PORT);
  final CommandXboxController operatorController = new CommandXboxController(1);

  public static DataLog dataLog = DataLogManager.getLog();

  public Robot() {
    DataLogManager.start();
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    ElevatorMechanism.updateAll();
  }

}
