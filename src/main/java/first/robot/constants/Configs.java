// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

/** Add your docs here. */
public class Configs {
    public static TalonFXConfiguration getElevatorConfiguration() {
        TalonFXConfiguration elevatorConfigs = new TalonFXConfiguration();
        Slot0Configs slot0Configs = elevatorConfigs.Slot0;
        MotionMagicConfigs motionMagicConfigs = elevatorConfigs.MotionMagic;
        slot0Configs.kG = 0.2;
        slot0Configs.kV = 0.1;
        slot0Configs.kA = 0.01;
        slot0Configs.kP = 1.6;
        slot0Configs.kI = 0.01;
        slot0Configs.kD = 0.1;
        motionMagicConfigs.MotionMagicCruiseVelocity = 360;
        motionMagicConfigs.MotionMagicAcceleration = 380;
        motionMagicConfigs.MotionMagicJerk = 1500;

        return elevatorConfigs;
    }
}
