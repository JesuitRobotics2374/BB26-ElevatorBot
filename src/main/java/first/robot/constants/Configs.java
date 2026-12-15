// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

/** Add your docs here. */
public class Configs {
    public static final double SUPPLY = 70;
    public static final double STATOR = 60;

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

        motionMagicConfigs.MotionMagicCruiseVelocity = 100;
        motionMagicConfigs.MotionMagicAcceleration = 380;
        motionMagicConfigs.MotionMagicJerk = 1500;

        return elevatorConfigs;
    }

    public static TalonFXSConfiguration getArmConfiguration() {
        TalonFXSConfiguration armConfiguration = new TalonFXSConfiguration();
        Slot0Configs slot0Configs = armConfiguration.Slot0;
        MotionMagicConfigs motionMagicConfigs = armConfiguration.MotionMagic;

        slot0Configs.kS = 0.4; // Static gain to overcome static friction, perhaps not needed
        slot0Configs.kV = 0.15; // Output per unit target velocity, perhaps not needed
        slot0Configs.kA = 0.015; // Output per unit target acceleration, perhaps not needed
        slot0Configs.kP = 1.6; // Controls the response to position error—how much the motor reacts to the
                               // difference between the current position and the target position.
        slot0Configs.kI = 0.01;
        slot0Configs.kD = 0.1;

        motionMagicConfigs.MotionMagicCruiseVelocity = 40; // Target velocity in rps
        motionMagicConfigs.MotionMagicAcceleration = 380; // Target acceleration in rps/s
        motionMagicConfigs.MotionMagicJerk = 1500; // Target jerk in rps/s/s

        armConfiguration.Commutation.MotorArrangement = MotorArrangementValue.Minion_JST;
        armConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        armConfiguration.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        
        armConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
        armConfiguration.CurrentLimits.SupplyCurrentLimit = SUPPLY;
        armConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;
        armConfiguration.CurrentLimits.StatorCurrentLimit = STATOR;

        return armConfiguration;
    }

    public static TalonFXConfiguration getIntakeConfiguration() {
        TalonFXConfiguration intakeConfiguration = new TalonFXConfiguration();
        Slot0Configs slot0Configs = intakeConfiguration.Slot0;
        MotionMagicConfigs motionMagicConfigs = intakeConfiguration.MotionMagic;

        slot0Configs.kS = 0; // Static gain to overcome static friction, perhaps not needed
        slot0Configs.kV = 0.11; // Output per unit target velocity, perhaps not needed
        slot0Configs.kP = 0.1; // Controls the response to position error—how much the motor reacts to the
                               // difference between the current position and the target position.
        slot0Configs.kI = 0;
        slot0Configs.kD = 0;

        motionMagicConfigs.MotionMagicCruiseVelocity = 360; // Target velocity in rps
        motionMagicConfigs.MotionMagicAcceleration = 380; // Target acceleration in rps/s
        motionMagicConfigs.MotionMagicJerk = 1500; // Target jerk in rps/s/s

        return intakeConfiguration;
    }
}