package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.datalog.DoubleLogEntry;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import first.robot.Robot;
import first.robot.constants.ArmConstants;
import first.robot.constants.Configs;
import first.robot.constants.Devices;

public class IntakeMechanism implements Mechanism {
    private TalonFX intakeMotor;
    private CANrange canRange;

    private boolean isIntaking = false;
    private boolean isOuttaking = false;
    private int intakeDetectionClock = 0;

    public final DoubleLogEntry voltageIntakeLog;

    private double voltageIntake; // voltage of arm motor 2

    /** Constructs the intake mechanism and initializes the motor and CANrange. */
    public IntakeMechanism() {
        this.intakeMotor = new TalonFX(Devices.INTAKE_MOTOR_ID, Devices.CANBUS_s1);
        this.canRange = new CANrange(Devices.CANRANGE_ID, Devices.CANBUS_s1);

        TalonFXConfiguration intakeConfiguration = Configs.getIntakeConfiguration();

        intakeMotor.getConfigurator().apply(intakeConfiguration);
        intakeMotor.configNeutralMode(NeutralModeValue.Brake);

        var log = Robot.dataLog;
        voltageIntakeLog = new DoubleLogEntry(log, "voltage/log");

        isIntaking = false;
        isOuttaking = false;
    }

    /** Creates a repeating command that holds, intakes, or outtakes based on intake state and sensor detection. */
    public Command holdIntake() {
        return runRepeatedly(() -> {
            double distance = canRange.getDistance().getValueAsDouble();

            if (isOuttaking) {
                System.out.println("MOTOR OUTTAKE BRANCH");
                intakeMotor.setControl(
                        new VoltageOut(ArmConstants.OUTTAKE_VOLTAGE));
            } else if (isIntaking) {
                intakeMotor.setControl(
                        new VoltageOut(ArmConstants.INTAKE_VOLTAGE));

                if (distance < ArmConstants.MIN_PULSE_DISTANCE) {
                    intakeDetectionClock++;

                    if (intakeDetectionClock >= 5) {
                        isIntaking = false;
                        intakeDetectionClock = 0;
                    }
                }
            } else if (distance < ArmConstants.MIN_PULSE_DISTANCE) {
                intakeMotor.setControl(
                        new VoltageOut(ArmConstants.INTAKE_HOLD_VOLTAGE));
            } else {
                intakeMotor.setControl(new VoltageOut(0));
            }
        }).named("Hold Intake");
    }

    /** Creates a pulsing intake command until an object is no longer detected or intaking toggles off. */
    public Command pulseCommand() {
        return run(coroutine -> {
            int clock = 0;

            while (!isIntaking && canRange.getDistance().getValueAsDouble() < ArmConstants.MIN_PULSE_DISTANCE) {
                clock++;

                if (clock >= 12) {
                    intakeMotor.setControl(new VoltageOut(0));
                    clock = 0;
                } else {
                    intakeMotor.setControl(new VoltageOut(ArmConstants.INTAKE_VOLTAGE));
                }

                coroutine.yield();
            }
        })
                .named("Pulse Command");
    }

    /** Creates a command that toggles intake operation on or off. */
    public Command intake() {
        return run(coroutine -> {
            isOuttaking = false;

            if (isIntaking) {
                isIntaking = false;
            } else {
                isIntaking = true;
                intakeDetectionClock = 0;
            }

            return;
        }).named("Toggle Intake");
    }

    /** Creates a command that toggles outtake operation on or off. */
    public Command outtake() {
        return run(coroutine -> {
            isIntaking = false;
            intakeDetectionClock = 0;

            isOuttaking = !isOuttaking;

            if (isOuttaking) {
                intakeMotor.setControl(
                        new VoltageOut(ArmConstants.OUTTAKE_VOLTAGE));
            }

            System.out.println("Outtake toggled: " + isOuttaking);
        }).named("Toggle Outtake");
    }

    /** Creates a command that stops the motor and clears intake and outtake state. */
    public Command stop() {
        return run(coroutine -> {
            isIntaking = false;
            isOuttaking = false;
            intakeDetectionClock = 0;

            intakeMotor.setControl(new VoltageOut(0));
            return;
        }).named("Stop Intake");
    }

    /** Returns whether the intake motor is currently moving. */
    public boolean isRunning() {
        return Math.abs(intakeMotor.getRotorVelocity().getValueAsDouble()) > 0;
    }

    /** Updates the logged intake motor voltage measurement. */
    public void updateAll() {
        voltageIntake = intakeMotor.getMotorVoltage().getValueAsDouble();

        voltageIntakeLog.append(voltageIntake);
    }
}
