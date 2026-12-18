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
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.robot.constants.Configs;
import first.robot.constants.Devices;
import first.robot.constants.ElevatorConstants;
import first.robot.Robot;

public class ElevatorMechanism implements Mechanism {
    private TalonFX elevatorMotor1; // motor 1
    private TalonFX elevatorMotor2; // motor 2
    private double elevatorPos; // current elevator pos updated by deault command
    private double targetPos; // desired elevator pos

    public final DoubleLogEntry voltageLog;
    public final DoubleLogEntry statorCurrentLog;
    public final DoubleLogEntry supplyCurrentLog;
    public final DoubleLogEntry velocityLog;

    // log
    private double velocity; // velocity of elevator motors, updated periodically
    private double statorCurrent; // stator current of elevator motors, updated periodically
    private double supplyCurrent; // supply current of elevator motors, updated periodically
    private double voltage; // voltage of elevator motors, updated periodically

    /**
     * Constructs the elevator mechanism and initializes motors, follower mode, and
     * logging.
     */
    public ElevatorMechanism() {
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
     * Sets the elevator target position used by position-holding logic.
     *
     * @param newTargetPos desired elevator position
     */
    public void setTargetPos(double newTargetPos) {
        targetPos = newTargetPos;
    }

    /**
     * Creates a command that sets the elevator encoder position and target
     * position.
     *
     * @param newElevatorPos position to set
     * @return command that applies the elevator position
     */
    public Command setElevatorPos(double newElevatorPos) {
        return run(coroutine -> {
            elevatorMotor1.setPosition(newElevatorPos);
            targetPos = newElevatorPos;
            return;
        })
                .named("Set Elevator Position");
    }

    /**
     * Creates a command that stops the elevator and preserves its current target.
     */
    public Command stopElevator() {
        return run(coroutine -> {
            elevatorMotor1.stopMotor();

            targetPos = elevatorPos;
        })
                .named("Stop Elevator");
    }

    /**
     * Creates a command that continuously applies a requested elevator voltage.
     *
     * @param voltage voltage to apply
     * @return command that moves the elevator with voltage
     */
    public Command moveWithVoltage(double voltage) {
        return run(coroutine -> {
            while (true) {
                elevatorMotor1.setControl(new VoltageOut(voltage));
                coroutine.yield();
            }
        }).whenCanceled(() -> {
            elevatorMotor1.stopMotor();
            targetPos = elevatorPos;
        })
                .named("Move Elevator With Voltage");
    }

    /**
     * Creates a command that corrects the target position to the current elevator
     * position.
     */
    public Command correctTargetPos() {
        return run(coroutine -> {
            targetPos = elevatorPos;
        })
                .named("Correct Elevator Target Pos");
    }

    /**
     * Creates a repeating command that holds the elevator at its target position.
     */
    public Command holdAtPosition() {
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            coroutine.yield();
        })
                .named("Hold Elevator at Position");
    }

    /**
     * Creates a command that moves the elevator to an absolute position.
     *
     * @param newPos desired elevator position
     * @return command that moves the elevator
     */
    public Command moveToPosition(double newPos) {
        return run(coroutine -> {
            targetPos = newPos;
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
            coroutine.waitUntil(
                    () -> atPosition(targetPos) || isStalled(initialCurrent, ElevatorConstants.ELEVATOR_FAULT_SPIKE));
            System.out.println("Target Position: " + targetPos);
            return;
        })
                .named("Move Elevator to Position");
    }

    /**
     * Creates a command that moves the elevator by a relative position change.
     *
     * @param delta position change in rotations
     * @return command that changes the elevator position
     */
    public Command changePosition(double delta) {
        return run(coroutine -> {
            targetPos = Math.clamp(elevatorPos + delta,
                    ElevatorConstants.MIN_HEIGHT, ElevatorConstants.MAX_HEIGHT);
            System.out.println("Elevator Position: " + elevatorPos);

            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            elevatorMotor1.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
            coroutine.waitUntil(
                    () -> atPosition(targetPos) || isStalled(initialCurrent, ElevatorConstants.ELEVATOR_FAULT_SPIKE));

            System.out.println("Target Position: " + targetPos);

            return;
        })
                .named("Change Elevator Position");
    }

    public Command manualChangePosition(double delta) {
        return run(coroutine -> {
            while (true) {
                targetPos = Math.clamp(
                        targetPos + delta,
                        ElevatorConstants.MIN_HEIGHT,
                        ElevatorConstants.MAX_HEIGHT);

                elevatorMotor1.setControl(
                        new MotionMagicVoltage(targetPos)
                                .withEnableFOC(true)
                                .withOverrideBrakeDurNeutral(true));

                coroutine.yield();
            }
        }).whenCanceled(() -> {
            targetPos = elevatorPos;
        }).named("Manual Change Elevator Position");
    }

    /**
     * Checks whether the elevator is within tolerance of a target position.
     *
     * @param newPos target position to check
     * @return true if the elevator is at the target position
     */
    private boolean atPosition(double newPos) {
        return Math.abs(elevatorPos - newPos) <= 0.4;
    }

    /**
     * Creates a command that drives the elevator downward until a stall is
     * detected.
     */
    public Command homingElevator() {
        double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        double spikeChange = ElevatorConstants.ELEVATOR_HOMING_SPIKE_CHANGE;
        return run(coroutine -> {
            elevatorMotor1.setVoltage(ElevatorConstants.ELEVATOR_HOMING_VOLTAGE);

            try {
                Thread.sleep(50);
            } catch (InterruptedException e) {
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

    /** Creates a command that raises the elevator until a stall is detected. */
    public Command findMax() {
        double initialCurrent = elevatorMotor1.getStatorCurrent().getValueAsDouble();
        double spikeChange = ElevatorConstants.ELEVATOR_HOMING_SPIKE_CHANGE;

        return run(coroutine -> {
            elevatorMotor1.setVoltage(-ElevatorConstants.ELEVATOR_HOMING_VOLTAGE);

            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));

            elevatorMotor1.setVoltage(0.0);

            System.out.println("Max Height (rotations): " + elevatorPos);

            coroutine.park();
        })
                .named("Find Elevator Max");
    }

    /**
     * Checks whether either elevator motor is stalled compared with its initial
     * current.
     *
     * @param initialCurrent current measured before motion began
     * @param spikeChange    current increase that indicates stalling
     * @return true if either elevator motor is stalled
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

    // GETTERS

    /** Returns the elevator target position. */
    public double getTargetPos() {
        return targetPos;
    }

    /** Returns the elevator's current measured position. */
    public double getElevatorPos() {
        return elevatorPos;
    }

    /** Returns the elevator motor's current velocity. */
    public double getVelocity() {
        return velocity;
    }

    /** Updates elevator measurements and appends them to the data log. */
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