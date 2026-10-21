// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.math.autodiff.Slice.None;
import org.wpilib.tunable.TunableBackend.PublishedTunable;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import first.robot.constants.Devices;
import first.robot.constants.ElevatorConstants;

/** TaAn example class demonstrating basic use of mechanisms and commands. */
public class ElevatorMechanism implements Mechanism {
    private TalonFX elevatorMotor1;
    private TalonFX elevatorMotor2;
    private boolean hasReachedLimit = false;
    private boolean currentlyMovingDown = false;
    private double elevatorPos = 0.0;
    private boolean zeroElevator = false;

    public ElevatorMechanism() {
        this.elevatorMotor1 = new TalonFX(Devices.ELEVATOR_MOTOR_1_ID, Devices.CANBUS);
        this.elevatorMotor2 = new TalonFX(Devices.ELEVATOR_MOTOR_2_ID, Devices.CANBUS);
        // Limit Switches?
        TalonFXConfiguration talonFXConfigs = new TalonFXConfiguration();
        Slot0Configs slot0Configs = talonFXConfigs.Slot0;
        MotionMagicConfigs motionMagicConfigs = talonFXConfigs.MotionMagic;
        AM_MagSwitchData magnetSensorConfigs = new AM_MagSwitchData();
        magnetSensorConfigs.SensorDirection = SensorDirectionValue.Clockwise_Positive;

        slot0Configs.kG = 0.2;
        slot0Configs.kV = 0.1;
        slot0Configs.kA = 0.01;
        slot0Configs.kP = 1.6;
        slot0Configs.kI = 0.01;
        slot0Configs.kD = 0.1;
        motionMagicConfigs.MotionMagicCruiseVelocity = 360;
        motionMagicConfigs.MotionMagicAcceleration = 380;
        motionMagicConfigs.MotionMagicJerk = 1500;

        elevatorMotor1.getConfigurator().apply(talonFXConfigs);
        elevatorMotor1.getConfigurator().apply(slot0Configs);
        elevatorMotor1.getConfigurator().apply(motionMagicConfigs);
        elevatorMotor1.getConfigurator().apply(magnetSensorConfigs);

        elevatorMotor2.setControl(new Follower(elevatorMotor1.getDeviceID(), MotorAlignmentValue.Aligned));

    }

    public void stopElevator() {
        elevatorPos = elevatorMotor1.getPosition().getValueAsDouble();

        MotionMagicVoltage m_request = new MotionMagicVoltage(elevatorPos);
        elevatorMotor1.setControl(m_request);

        elevatorMotor1.stopMotor();
        elevatorMotor1.configNeutralMode(NeutralModeValue.Brake);
        currentlyMovingDown = false;
    }

    public void elevatorMoveToPos(double pos) {
        if ((pos < elevatorMotor1.getPosition().getValueAsDouble()) && (pos >= 0.0)) {
            currentlyMovingDown = true;
        } else if ((pos < elevatorMotor1.getPosition().getValueAsDouble()) && (pos <= ElevatorConstants.MAX)) {
            currentlyMovingDown = false;
        }
        MotionMagicVoltage m_request = new MotionMagicVoltage(pos);
        elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));
    }
    public void movetopos(double delta) {
        if (hasReachedLimit) {
            System.out.println("Cancelled elevator move down: at bottom!")
            return;
        } else if (Double.isNaN(delta)){
            elevatorMoveToPos(elevatorPos-ElevatorConstants.INCREMENT);
        } else {
            elevatorMoveToPos(elevatorPos+delta);
        }
    }

    public void moveToEstimatedZero() {

    }

    public void setPositionElevator(double position) {

    }
}
