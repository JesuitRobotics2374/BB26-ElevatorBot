// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

@Teleop
public class ElevatorTeleop implements OpMode {
  public ElevatorTeleop(Robot robot) {
    robot.operatorController.y().onTrue(robot.ElevatorMechanism.holdAtPosition());

    robot.operatorController.a().onTrue(robot.ElevatorMechanism.changePosition(5));
    robot.operatorController.x().onTrue(robot.ElevatorMechanism.changePosition(-5.0));
    robot.operatorController.b().onTrue(robot.ElevatorMechanism.homingElevator());
  }
}
