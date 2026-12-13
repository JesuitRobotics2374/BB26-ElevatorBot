// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.units.measure.Time;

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

    public final DoubleLogEntry voltageLog;
    public final DoubleLogEntry statorCurrentLog;
    public final DoubleLogEntry supplyCurrentLog;
    public final DoubleLogEntry velocityLog;

    private Robot robot;

    // log ts
    private double velocity; //velocity of elevator motors, updated periodically
    private double statorCurrent; //stator current of elevator motors, updated periodically
    private double supplyCurrent; //supply current of elevator motors, updated periodically
    private double voltage; //voltage of elevator motors, updated periodically

    /**
     * Constructor for Elevator.
     */
    public ElevatorMechanism(Robot robot) {
        this.robot = robot;
        this.elevatorMotor1 = new TalonFX(Devices.ELEVATOR_MOTOR_1_ID, Devices.CANBUS_s1);
        this.elevatorMotor2 = new TalonFX(Devices.ELEVATOR_MOTOR_2_ID, Devices.CANBUS_s1);

        var log = Robot.dataLog;

        TalonFXConfiguration elevatorConfigs = Configs.getElevatorConfiguration();
        elevatorMotor1.getConfigurator().apply(elevatorConfigs);
        elevatorMotor2.getConfigurator().apply(elevatorConfigs);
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

    public Command setElevatorPos(double newElevatorPos) {
        return run(coroutine -> {
            elevatorMotor1.setPosition(newElevatorPos);
            targetPos = newElevatorPos;
            return;
        })
        .named("Elevator Set Position");
    }

    /**
     * Background coroutine used when nothing is running to hold position.
     * @return
     */
    public Command holdAtPosition() {
        System.out.println("Hold at Position");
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
        return run(coroutine -> {
            targetPos = newPos;
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
            coroutine.waitUntil(() -> atPosition(targetPos) || isStalled(initialCurrent, ElevatorConstants.ELEVATOR_FAULT_SPIKE));
            System.out.println("Target Position: " + targetPos);
            return;
        })
        .named("Move to Position");
    }
     
    /**
     * Moves up or down by a specific amount based on the delta provided. (In rotations)
     * @param delta
     * @return
     */
    public Command changePosition(double delta) {
        return run(coroutine -> {
            targetPos = Math.clamp(elevatorMotor1.getPosition().getValueAsDouble() + delta, ElevatorConstants.MIN_HEIGHT, ElevatorConstants.MAX_HEIGHT);
            System.out.println("Elevator Position: " + elevatorMotor1.getPosition().getValueAsDouble());

            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));
            
            double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
            coroutine.waitUntil(() -> atPosition(targetPos) || isStalled(initialCurrent, ElevatorConstants.ELEVATOR_FAULT_SPIKE));

            System.out.println("Target Position: " + targetPos);
            
            return;
        })
        .named("Move to Position");
    }

    private boolean atPosition(double newPos) {
        return Math.abs(elevatorMotor1.getPosition().getValueAsDouble() - newPos) <= 0.4;
    }

    /**
     * Finds the 0 position and goes to ground 0.
     * @return
     */
    public Command homingElevator() {
        double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        double spikeChange = ElevatorConstants.ELEVATOR_HOMING_SPIKE_CHANGE;
        return run(coroutine -> {
            elevatorMotor1.setVoltage(ElevatorConstants.ELEVATOR_HOMING_VOLTAGE);

            try {
                Thread.sleep(50);
            } catch (InterruptedException e) {
                // TODO Auto-generated catch block
                e.printStackTrace();
            }

            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));
            System.out.println("STALLED");
            elevatorMotor1.setPosition(0);
            targetPos = ElevatorConstants.MIN_HEIGHT;
            elevatorMotor1.setVoltage(0.0);
            return;
        })
        .named("Zero Elevator");
    }

    /**
     * Raises the elevator until the current spike. It will 
     * @return
     */
    public Command findMax() {
        double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        double spikeChange = ElevatorConstants.ELEVATOR_HOMING_SPIKE_CHANGE;

        return run(coroutine -> {
            elevatorMotor1.setVoltage(-ElevatorConstants.ELEVATOR_HOMING_VOLTAGE);

            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));

            elevatorMotor1.setVoltage(0.0);

            System.out.println("Max Height (rotations): " + elevatorMotor1.getPosition());
            
            coroutine.park();
        })
        .named("Find Max");
    }

    //HELPER FUNCTIONS

    /**
     * If the current spikes and the velocity of the motor is within the error, so that the elevator is stalled, this function will return true.
     * @param initialCurrent
     * @param spikeChange
     * @return boolean isStalled
     */
    public boolean isStalled(double initialCurrent, double spikeChange) {
        double error = 0.1;
        boolean isStalled1 = elevatorMotor1.getStatorCurrent().getValueAsDouble() - initialCurrent > spikeChange 
                            && Math.abs(elevatorMotor1.getVelocity().getValueAsDouble()) <= error;
        boolean isStalled2 = elevatorMotor2.getStatorCurrent().getValueAsDouble() - initialCurrent > spikeChange 
                            && Math.abs(elevatorMotor2.getVelocity().getValueAsDouble()) <= error;
        
        if (isStalled1 || isStalled2) {
            System.out.println("Elevator Stalled");
        }

        return isStalled1 || isStalled2;
    }
    
    //GETTERS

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

    public boolean isSafeToMoveDown() {
        double tagDistanceX = Math.abs(robot.vision.getNearestTag().getX() - robot.drivetrain.estimator.getEstimatedPose().getX());
        double tagDistanceY = Math.abs(robot.vision.getNearestTag().getY() - robot.drivetrain.estimator.getEstimatedPose().getY());

        double distanceToTag = Math.sqrt(tagDistanceX * tagDistanceX + tagDistanceY * tagDistanceY);

        if (distanceToTag < ElevatorConstants.ELEVATOR_SAFE_DISTANCE) {
            return false;
        } else {
            return true;
        }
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