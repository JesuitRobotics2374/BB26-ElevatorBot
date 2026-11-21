// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.datalog.BooleanLogEntry;
import org.wpilib.datalog.DataLog;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.framework.OpModeRobot;
import first.robot.constants.DriverConstants;
import first.robot.mechanisms.ArmMechanism;
import first.robot.mechanisms.ExampleMechanism;
import org.wpilib.system.DataLogManager;
import org.wpilib.command3.button.CommandXboxController;




public class Robot extends OpModeRobot {
  final ArmMechanism ArmMechanism = new ArmMechanism();
  final CommandXboxController operatorController =
      new CommandXboxController(DriverConstants.OPERATOR_CONTROLLER_PORT);

  public static DataLog log = DataLogManager.getLog();
  public static Object dataLog;

  public Robot() {
    DataLogManager.start();
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }
}
