package first.robot.mechanisms;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.datalog.DoubleLogEntry;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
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

    private boolean isIntaking;
    
    public final DoubleLogEntry voltageIntakeLog;
    
    private double voltageIntake; // voltage of arm motor 2

    public IntakeMechanism() {
        this.intakeMotor = new TalonFX(Devices.INTAKE_MOTOR_ID, Devices.CANBUS_s1);
        this.canRange = new CANrange(Devices.CANRANGE_ID, Devices.CANBUS_s1);

        TalonFXConfiguration intakeConfiguration = Configs.getIntakeConfiguration();
       
        intakeMotor.getConfigurator().apply(intakeConfiguration);
        intakeMotor.configNeutralMode(NeutralModeValue.Brake);


        
        var log = Robot.dataLog;
        voltageIntakeLog = new DoubleLogEntry(log, "voltage/log");

        isIntaking = false;
    }

    public Command pulseCommand() {
        return run(coroutine -> {
            int clock = 0;
            MotionMagicVelocityVoltage m_request = new MotionMagicVelocityVoltage(ArmConstants.INTAKE_SPEED);

            while (!isIntaking && canRange.getDistance().getValueAsDouble() < ArmConstants.MIN_PULSE_DISTANCE) {
                clock++;

                if (clock >= 12) {
                    intakeMotor.setControl(m_request);
                    clock = 0;
                }
                else {
                    intakeMotor.setControl(new MotionMagicVelocityVoltage(0));
                }

                coroutine.yield();
            }
        })
        .named("Pulse Command");
    }

     /**
     * Intake at a set speed
     * 
     * @return Command to intake
     */
    public Command intake() {
        return run(coroutine -> {
            MotionMagicVelocityVoltage m_request;

            if (!isIntaking) {
                isIntaking = true;
                m_request = new MotionMagicVelocityVoltage(ArmConstants.INTAKE_SPEED);
                intakeMotor.setControl(m_request);
            } else {
                isIntaking = false;
                m_request = new MotionMagicVelocityVoltage(0);
                intakeMotor.setControl(m_request);
            }

            return;
        })
        .named("Intake");
    }

        /**
     * intake at a set speed
     * 
     * @return
     */
    public Command outtake() {
        return run(coroutine -> {
            MotionMagicVelocityVoltage m_request = new MotionMagicVelocityVoltage(-ArmConstants.INTAKE_SPEED);
            
            if (!isIntaking) {
                isIntaking = true;
                m_request = new MotionMagicVelocityVoltage(-ArmConstants.INTAKE_SPEED);
                intakeMotor.setControl(m_request);
            } else {
                isIntaking = false;
                m_request = new MotionMagicVelocityVoltage(0);
                intakeMotor.setControl(m_request);
            }

            coroutine.park();
        })
        .named("Intake");
    }

    /**
     * return IsIntaking
     * 
     * @return
     */
    public boolean isRunning() {
        return Math.abs(intakeMotor.getRotorVelocity().getValueAsDouble()) > 0;
    }

    public void updateAll() {
        voltageIntake = intakeMotor.getMotorVoltage().getValueAsDouble();

        voltageIntakeLog.append(voltageIntake);
    }
}
