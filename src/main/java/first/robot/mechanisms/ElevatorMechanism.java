// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.datalog.DataLog;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.system.DataLogManager;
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
import first.robot.Robot;

public class ElevatorMechanism implements Mechanism {
    private TalonFX elevatorMotor1; //motor 1
    private TalonFX elevatorMotor2; //motor 2
    private double elevatorPos = 0.0; // current elevator pos updated by deault command
    private double targetPos; // desired elevator pos
    private double maxPos = 10; //max pos

    public final DoubleLogEntry voltageLog;
    public final DoubleLogEntry statorCurrentLog;
    public final DoubleLogEntry supplyCurrentLog;
    public final DoubleLogEntry velocityLog;

    // log ts
    private double velocity; //velocity of elevator motors, updated periodically
    private double statorCurrent; //stator current of elevator motors, updated periodically
    private double supplyCurrent; //supply current of elevator motors, updated periodically
    private double voltage; //voltage of elevator motors, updated periodically

    /**
     * Constructor for Elevator.
     */
    public ElevatorMechanism() {
        this.elevatorMotor1 = new TalonFX(Devices.ELEVATOR_MOTOR_1_ID, Devices.CANBUS);
        this.elevatorMotor2 = new TalonFX(Devices.ELEVATOR_MOTOR_2_ID, Devices.CANBUS);

        var log = Robot.dataLog;

        TalonFXConfiguration elevatorConfigs = Configs.getElevatorConfiguration();
        elevatorMotor1.getConfigurator().apply(elevatorConfigs);
        elevatorMotor1.configNeutralMode(NeutralModeValue.Brake);

        elevatorMotor2.setControl(new Follower(Devices.ELEVATOR_MOTOR_1_ID, MotorAlignmentValue.Opposed));

        voltageLog = new DoubleLogEntry(log, "Elevator/Voltage");
        statorCurrentLog = new DoubleLogEntry(log, "Elevator/StatorCurrent");
        supplyCurrentLog = new DoubleLogEntry(log, "Elevator/SupplyCurrent");
        velocityLog = new DoubleLogEntry(log, "Elevator/Velocity");
    }

    /**
     * Sets the new targetPos for holdAtPosition
     * @param newTargetPos
     */
    public void setTargetPos(double newTargetPos) {
        targetPos = newTargetPos;
    }
    /**
     * Background coroutine used when nothing is running to hold position.
     * @return
     */
    public Command holdAtPosition() {
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            coroutine.yield();
        })
        .named("Hold at Position");

    }
    /**
     * Moves to position and changes target pos
     * @param newPos 
     * @return
     */
    public Command moveToPosition(double newPos) {
        targetPos = newPos;
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            coroutine.waitUntil(() -> elevatorPos == newPos);
        })
        .named("Move to Position");
    }
     
    /**
     * Moves up or down by a specific amount based on the delta provided. (In rotations)
     * @param delta
     * @return
     */
    public Command changePosition(double delta) {
        targetPos += delta;
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            coroutine.waitUntil(() -> elevatorPos == targetPos + delta);
        })
        .named("Move to Position");
    }
    /**
     * Finds the 0 position and goes to ground 0.
     * @return
     */
    private Command homingElevator() {
        double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        double spikeChange = 2.0;
        return run(coroutine -> {
            while (elevatorMotor1.getStatorCurrent().getValueAsDouble() - initialCurrent < spikeChange) {
                double targetPos = elevatorPos - ElevatorConstants.ZERO_INCREMENT;
                MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
                elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

                coroutine.yield();
            }
            coroutine.park();
        })
        .named("Soft Stop");
    }
    /**
     * Getter for targetPos
     * @return
     */
    public double getTargetPos() {
        return targetPos;
    }
    /**
     * Getter for elevatorPos
     * @return
     */
    public double getElevatorPos() {
        return elevatorPos;
    }
    /**
     * Getter for velocity
     * @return
     */
    public double getVelocity() {
        return velocity;
    }
    /**
     * Updates different things, called by periodic in Robot.java.
     * Datalog with elevatorPos, statorCurrent, supplyCurrent, velocity, and voltage.
     */
    public void updateAll() {
        elevatorPos = elevatorMotor1.getPosition().getValueAsDouble();

        statorCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        supplyCurrent = elevatorMotor1.getSupplyCurrent().getValueAsDouble();
        velocity = elevatorMotor1.getVelocity().getValueAsDouble();
        voltage = elevatorMotor1.getMotorVoltage().getValueAsDouble();

        voltageLog.append(voltage);
        statorCurrentLog.append(statorCurrent);
        supplyCurrentLog.append(supplyCurrent);
        velocityLog.append(velocity);
    }
}