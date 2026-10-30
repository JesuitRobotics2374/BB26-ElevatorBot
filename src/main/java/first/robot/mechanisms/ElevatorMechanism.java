// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.MockTelemetryBackend.LogStringValue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.constants.Configs;
import first.robot.constants.Devices;
import first.robot.constants.ElevatorConstants;

/** TaAn example class demonstrating basic use of mechanisms and commands. */
public class ElevatorMechanism implements Mechanism {
    private TalonFX elevatorMotor1;
    private TalonFX elevatorMotor2;
    private double elevatorPos = 0.0; // current elevator pos updated by deault command
    private double targetPos; // desired elevator pos
    private double maxPos = 10;

    private double velocity;
    private double statorCurrent;
    private double supplyCurrent;
    private double voltage;

    private Telemetry logger;

    public ElevatorMechanism() {
        this.elevatorMotor1 = new TalonFX(Devices.ELEVATOR_MOTOR_1_ID, Devices.CANBUS);
        this.elevatorMotor2 = new TalonFX(Devices.ELEVATOR_MOTOR_2_ID, Devices.CANBUS);

        TalonFXConfiguration elevatorConfigs = Configs.getElevatorConfiguration();
        elevatorMotor1.getConfigurator().apply(elevatorConfigs);
        elevatorMotor1.configNeutralMode(NeutralModeValue.Brake);

        elevatorMotor2.setControl(new Follower(Devices.ELEVATOR_MOTOR_1_ID, MotorAlignmentValue.Opposed));
    }

    public void setTargetPos(double newTargetPos) {
        targetPos = newTargetPos;
    }

    public Command holdAtPosition() {
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));
            updateAll();

            coroutine.yield();
        })
        .named("Hold at Position");

    }

    public Command moveToPosition(double newPos) {
        targetPos = newPos;
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));
            updateAll();

            coroutine.waitUntil(() -> elevatorPos == newPos);
        })
        .named("Move to Position");
    }

    private Command homingElevator() {
        double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        double spikeChange = 2.0;
        return run(coroutine -> {
            while (elevatorMotor1.getStatorCurrent().getValueAsDouble() - initialCurrent < spikeChange) {
                double targetPos = elevatorPos - ElevatorConstants.ZERO_INCREMENT;
                moveToPosition(targetPos);

                coroutine.yield();
            }
            coroutine.park();
        })
        .named("Soft Stop");
    }

    public double getTargetPos() {
        return targetPos;
    }

    public double getElevatorPos() {
        return elevatorPos;
    }

    public double getVelocity() {
        return velocity;
    }

    private void updateAll() {
        elevatorPos = elevatorMotor1.getPosition().getValueAsDouble();
        statorCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        supplyCurrent = elevatorMotor1.getSupplyCurrent().getValueAsDouble();
    }
}