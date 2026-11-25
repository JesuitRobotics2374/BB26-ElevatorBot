package first.robot.mechanisms;

import first.robot.constants.Devices;
import first.robot.constants.ArmConstants;
import first.robot.constants.Configs;

import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Time;

public class ArmMechanism implements Mechanism {

    private TalonFXS armMotor;
    private TalonFX intakeMotor;

    private double targetPos; // target arm Position (placeholder)
    private boolean isIntaking; // Whether arm is intaking or not
    private double currentPosition; // the position of the arm currently

    private boolean doPulse; // whether to pulse the intake

    // public final DoubleLogEntry voltageArmLog;
    // public final DoubleLogEntry voltageIntakeLog;

    // public final DoubleLogEntry statorCurrentLog;
    // public final DoubleLogEntry supplyCurrentLog;

    private double statorCurrent; // stator current of elevator motors, updated periodically
    private double supplyCurrent; // supply current of elevator motors, updated periodically
    private double voltageArm; // voltage of elevator motors, updated periodically
    private double voltageIntake; // voltage of arm motor 2

    /**
     * Constructor for the ArmMechanism
     */
    public ArmMechanism() {
        this.armMotor = new TalonFXS(Devices.ARM_MOTOR_ID, Devices.CANBUS_s1);
        this.intakeMotor = new TalonFX(Devices.INTAKE_MOTOR_ID, Devices.CANBUS_s1);

        TalonFXSConfiguration armConfiguration = Configs.getArmConfiguration();
        TalonFXConfiguration intakeConfiguration = Configs.getIntakeConfiguration();
        armMotor.getConfigurator().apply(armConfiguration);
        armMotor.configNeutralMode(NeutralModeValue.Brake);
        intakeMotor.getConfigurator().apply(intakeConfiguration);
        intakeMotor.configNeutralMode(NeutralModeValue.Brake);

        // voltageArmLog = new DoubleLogEntry(null, "voltage/log");
        // voltageIntakeLog = new DoubleLogEntry(null, "voltage/log");

        // statorCurrentLog = new DoubleLogEntry(null, "stator/log");
        // supplyCurrentLog = new DoubleLogEntry(null, "supply/log");

        isIntaking = false;

    }
    /* use waitUntill for moveToPosition, holdPosition, zeroArm  & intake. 
     */ 
    /**
     * moves to the desired position and return, changes the setpoint (blocking)
     * 
     * @param newPos
     * @return
     */
    public Command moveToPosition(double newPos) {
        return run(coroutine -> {
            targetPos = Math.clamp(newPos, ArmConstants.MIN_POS, ArmConstants.MAX_POS);

            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request);
            coroutine.waitUntil(() -> atPosition(targetPos)); // framework

            return;
        })
                .named("Move Forward");
    }

    /**
     * Changes position of arm by delta. Positive delta moves arm out, and negative delta moves arm in. (I think)
     * @param delta
     * @return Command to change position of arm by delta
     */
    public Command changePosition(double delta) {
        return run(coroutine -> {
            targetPos = Math.clamp(armMotor.getPosition().getValueAsDouble() + delta, ArmConstants.MIN_POS, ArmConstants.MAX_POS);
            System.out.println("Arm Position: " + armMotor.getPosition().getValueAsDouble());

            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            coroutine.waitUntil(() -> atPosition(targetPos));

            System.out.println("Target Position: " + targetPos);

            return;
        })
        .named("Change Position");
    }

    /**
     * default command, always moves to setPoint and holds there (nonblocking
     * 
     * @return
     */
    public Command holdPosition() {
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request);
            coroutine.yield();

        }) //does not need to call wait until becuase its already at the desired position
        .named("Hold Position");
    }

    /**
     * finding minimum arm position
     * 
     * @return
     
       // -Uses current spikes

     */

    public Command zeroArm() {
        return run(coroutine -> {
            double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();
            double spikeChange = 1.0;

            System.out.println("Zeroing Arm");
            
            armMotor.setVoltage(ArmConstants.HOMING_VOLTAGE);

            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));

            System.out.println("STALLED");
            armMotor.setPosition(0.0);
            targetPos = 0.0;
            armMotor.setVoltage(0.0);
            currentPosition = 0;
            
            return;
        })
        .named("Zero Arm");
    }
    
    /**
     * Raises the arm until the current spike. It will print out the max position. Should only be used to debug.
     * @return Command to find the max position of the arm
     */
    public Command findMax() {
        double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        double spikeChange = 1.0;
        return run(coroutine -> {
            armMotor.setVoltage(-ArmConstants.HOMING_VOLTAGE);

            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));

            armMotor.setVoltage(0.0);
            System.out.println("Max Position (rotations): " + armMotor.getPosition());
            coroutine.park();
        })
                .named("Find Max");
    }

    /**
     * Checks if the arm is at the specified position.
     * @param newPos The target position to check.
     * @return true if the arm is at the target position, false otherwise.
     */
    private boolean atPosition(double newPos) {
        return Math.abs(armMotor.getPosition().getValueAsDouble() - newPos) <= 0.05;
    }

    /**
     * Checks if the arm is stalled.
     * @param initialCurrent The initial current value.
     * @param spikeChange The change in current that indicates stalling.
     * @return true if the arm is stalled, false otherwise.
     */
    public boolean isStalled(double initialCurrent, double spikeChange) {
        double error = 0.05;
        boolean isStalled1 = armMotor.getStatorCurrent().getValueAsDouble() - initialCurrent >= spikeChange
                && Math.abs(armMotor.getVelocity().getValueAsDouble()) <= error;
        return isStalled1;
    }

    /**
     * intake at a set speed
     * 
     * @return
     */
    public Command intake() {
        return run(coroutine -> {
            MotionMagicVelocityVoltage m_request;

            if (!isIntaking) {
                isIntaking = true;
                m_request = new MotionMagicVelocityVoltage(ArmConstants.INTAKE_SPEED);
                intakeMotor.setControl(m_request);
                doPulse = true;
            } else {
                isIntaking = false;
                m_request = new MotionMagicVelocityVoltage(0);
                intakeMotor.setControl(m_request);
                doPulse = false;
                clock = 0;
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
                doPulse = false;
                clock = 0;
            } else {
                isIntaking = false;
                m_request = new MotionMagicVelocityVoltage(0);
                intakeMotor.setControl(m_request);
                doPulse = false;
                clock = 0;
            }

            coroutine.park();
        })
        .named("Intake");
    }

    /**
     * return target position
     * 
     * @param getNewTargetPos
     * @return
     */
    public double getTargetPos(double getNewTargetPos) {
        return targetPos = getNewTargetPos;
    }

    /**
     * return current position
     * 
     * @return
     */
    public double getCurrentPosition() {
        return armMotor.getPosition().getValueAsDouble();
    }

    /**
     * return velocity get from the motor
     * 
     * @return
     */
    public double getVelocity() {
        return armMotor.getVelocity().getValueAsDouble();
    }

    /**
     * return IsIntaking
     * 
     * @return
     */
    public boolean getIsIntaking() {
        if (intakeMotor.getRotorVelocity().getValueAsDouble() > 0) {
            return true;
        }
        return false;
    }

    private int clock;

    /**
     * Updates the current, voltage, and other relevant data for the arm mechanism.
     * This method should be called periodically to keep the data up-to-date.
     */
    public void updateAll() {
        statorCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        supplyCurrent = armMotor.getSupplyCurrent().getValueAsDouble();
        voltageArm = armMotor.getMotorVoltage().getValueAsDouble();
        voltageIntake = intakeMotor.getMotorVoltage().getValueAsDouble();

        
        if (doPulse) {
            if (clock++ > 15) {
                doPulse = false;
                clock = 0;

                MotionMagicVelocityVoltage m_request = new MotionMagicVelocityVoltage(ArmConstants.INTAKE_SPEED);
                intakeMotor.setControl(m_request);
            }
            else {
                intakeMotor.setControl(new MotionMagicVelocityVoltage(0));
            }
        }

        // statorCurrentLog.append(statorCurrent);
        // supplyCurrentLog.append(supplyCurrent);
        // voltageArmLog.append(voltageArm);
        // voltageIntakeLog.append(voltageIntake);
    }
}