// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.wpilib.units.Units.Rotations;

import static org.wpilib.units.Units.Rotations;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Distance;

import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import first.robot.constants.Devices;
import first.robot.constants.ElevatorConstants;

/** TaAn example class demonstrating basic use of mechanisms and commands. */
public class ElevatorMechanism implements Mechanism {
    private TalonFX elevatorMotor1;
    private TalonFX elevatorMotor2;
    private double elevatorPos = 0.0; // current elevator pos updated by deault command
    private double setPoint; // desired elevator pos
    private double maxHeight;
    private double velocity;

    public ElevatorMechanism() {
        this.elevatorMotor1 = new TalonFX(Devices.ELEVATOR_MOTOR_1_ID, Devices.CANBUS);
        this.elevatorMotor2 = new TalonFX(Devices.ELEVATOR_MOTOR_2_ID, Devices.CANBUS);
        // Limit Switches?
        TalonFXConfiguration talonFXConfigs = new TalonFXConfiguration();
        Slot0Configs slot0Configs = talonFXConfigs.Slot0;
        MotionMagicConfigs motionMagicConfigs = talonFXConfigs.MotionMagic;
        slot0Configs.kG = 0.2;
        slot0Configs.kV = 0.1;
        slot0Configs.kA = 0.01;
        slot0Configs.kP = 1.6;
        slot0Configs.kI = 0.01;
        slot0Configs.kD = 0.1;
        motionMagicConfigs.MotionMagicCruiseVelocity = 360;
        motionMagicConfigs.MotionMagicAcceleration = 380;
        motionMagicConfigs.MotionMagicJerk = 1500;

        //figure out 2027 softwarelimitswitch version
        //motionMagicConfigs.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        //motionMagicConfigs.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ElevatorConstants.MAX_HEIGHT.in(Rotations);
        //motionMagicConfigs.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        //motionMagicConfigs.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ElevatorConstants.MIN_HEIGHT.in(Rotations);

        elevatorMotor1.getConfigurator().apply(talonFXConfigs);
        elevatorMotor1.getConfigurator().apply(slot0Configs);
        elevatorMotor1.getConfigurator().apply(motionMagicConfigs);
        elevatorMotor1.configNeutralMode(NeutralModeValue.Brake);

     

    
    }
    public double getSetPoint(){

        return setPoint;
    }
    public double getElevatorPos(){

        return elevatorPos;
    }
    public double getVelocity(){

        return velocity;
    }
    public void setSetPoint(double newsetpoint){
        setPoint = newsetpoint;
    }

    public Command holdAtPosition() {
        return run(coroutine -> {
            driveTo(setPoint);
            coroutine.yield();
        })
        .named("Hold at Position");
        
    }
    public Command moveToPosition(double newPos) {
        setPoint = newPos;
        return run(coroutine -> {

            driveTo(setPoint);
            coroutine.waitUntil(() -> elevatorPos == newPos);
   
        })
        .named("Move to Position");
    }
    private Command homingElevator() {
        double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        double spikeChange = 2.0;
        return run(coroutine -> {
            while (elevatorMotor1.getStatorCurrent().getValueAsDouble() - initialCurrent < spikeChange){
                double targetPos = elevatorPos - ElevatorConstants.ZERO_INCREMENT;
                moveToPosition(targetPos);
                elevatorPos = targetPos;
            }
            coroutine.park();
        })
        .named("Soft Stop");
    }
    
    private void driveTo(double target){
        MotionMagicVoltage m_request = new MotionMagicVoltage(target);
        elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));
    }

}