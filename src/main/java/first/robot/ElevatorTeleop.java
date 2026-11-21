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
    //robot.ElevatorMechanism.setDefaultCommand(robot.ElevatorMechanism.holdAtPosition());

    configureElevatorButtons(robot);
  }
  
  private void configureElevatorButtons(Robot robot) {
    robot.operatorController.dpadRight().onTrue(robot.ElevatorMechanism.moveToPosition(75));
    robot.operatorController.dpadUp().onTrue(robot.ElevatorMechanism.moveToPosition(50));
    robot.operatorController.dpadLeft().onTrue(robot.ElevatorMechanism.moveToPosition(25));
    robot.operatorController.dpadDown().onTrue(robot.ElevatorMechanism.moveToPosition(0));

    robot.operatorController.a().onTrue(robot.ElevatorMechanism.changePosition(5));
    robot.operatorController.x().onTrue(robot.ElevatorMechanism.changePosition(-5.0));

    robot.operatorController.b().onTrue(robot.ElevatorMechanism.homingElevator());
  }
}
