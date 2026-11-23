// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;
import first.robot.constants.ArmConstants;

@Teleop
public class ArmTeleop implements OpMode {
  public ArmTeleop(Robot robot) {
    robot.operatorController.a().onTrue(robot.ArmMechanism.intake());
    //robot.operatorController.b().onTrue(robot.ArmMechanism.outtake());
    robot.operatorController.x().onTrue(robot.ArmMechanism.zeroArm());
    robot.operatorController.y().onTrue(robot.ArmMechanism.changePosition(1.0));
    robot.operatorController.b().onTrue(robot.ArmMechanism.changePosition(-1.0));
    
    robot.operatorController.dpadRight().onTrue(robot.ArmMechanism.moveToPosition(ArmConstants.MAX_POS)); //experimental values
    robot.operatorController.dpadLeft().onTrue(robot.ArmMechanism.moveToPosition(ArmConstants.MIN_POS));
    robot.operatorController.dpadDown().onTrue(robot.ArmMechanism.moveToPosition(((ArmConstants.MAX_POS + ArmConstants.MIN_POS)/2)));

  }
}
