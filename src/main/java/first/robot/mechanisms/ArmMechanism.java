package first.robot.mechanisms;

import first.robot.constants.Devices;
import first.robot.Robot;
import first.robot.constants.ArmConfigs;
import first.robot.constants.ArmConstants;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import org.wpilib.datalog.DataLog;
import org.wpilib.system.DataLogManager;

public class ArmMechanism implements Mechanism {

    private TalonFX armMotor;
    private TalonFX intakeMotor;

    private double targetPos; // target arm Position (placeholder)
    private boolean isIntaking; // Whether arm is intaking or not
    private double currentPosition; // the position of the arm currently

    public final DoubleLogEntry voltageArmLog;
    public final DoubleLogEntry voltageIntakeLog;

    public final DoubleLogEntry statorCurrentLog;
    public final DoubleLogEntry supplyCurrentLog;

    private double statorCurrent; // stator current of elevator motors, updated periodically
    private double supplyCurrent; // supply current of elevator motors, updated periodically
    private double voltageArm; // voltage of elevator motors, updated periodically
    private double voltageIntake; // voltage of arm motor 2

    public ArmMechanism() {
        this.armMotor = new TalonFX(Devices.ARM_MOTOR_ID, Devices.CANBUS);
        this.intakeMotor = new TalonFX(Devices.INTAKE_MOTOR_ID, Devices.CANBUS);

        TalonFXConfiguration armConfiguration = ArmConfigs.getArmConfiguration();
        armMotor.getConfigurator().apply(armConfiguration);
        armMotor.configNeutralMode(NeutralModeValue.Brake);
        intakeMotor.getConfigurator().apply(armConfiguration);
        intakeMotor.configNeutralMode(NeutralModeValue.Brake);

        voltageArmLog = new DoubleLogEntry(null, "voltage/log");
        voltageIntakeLog = new DoubleLogEntry(null, "voltage/log");

        statorCurrentLog = new DoubleLogEntry(null, "stator/log");
        supplyCurrentLog = new DoubleLogEntry(null, "supply/log");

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
        targetPos = newPos;

        return run(coroutine -> {
            
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request);
            coroutine.waitUntil(() -> currentPosition == newPos); // framework
            

        })
                .named("Move Forward");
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
        double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        double spikeChange = 1.0;
        return run(coroutine -> {
          System.out.println("method ran except other");
            armMotor.setVoltage(ArmConstants.HOMING_VOLTAGE);
            
            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));
            System.out.println("STALLED");
            armMotor.setPosition(0.0);
          
            armMotor.setVoltage(0.0);
            coroutine.park();
        })
        .named("Zero Arm");
    }

    public boolean isStalled(double initialCurrent, double spikeChange) {
        double error = 0.2;
        boolean isStalled1 = armMotor.getStatorCurrent().getValueAsDouble() - initialCurrent > spikeChange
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
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            intakeMotor.setControl(m_request);
            coroutine.waitUntil(() -> currentPosition == targetPos); 
        })  
                .whenCanceled(() -> intakeMotor.setPosition(targetPos))
                .named("intake");
    }

    /**
     * checks stator current of motor1
     * 
     * @return
     */
    public boolean motor1Bricked() {
        double current = armMotor.getStatorCurrent().getValueAsDouble();
        double error = 0.5;
        if (armMotor.getStatorCurrent().getValueAsDouble() < current - error) {
            System.out.println("motor1 is bricked");
            return true;
        }
        return false;
    }

    /**
     * checks stator current of motor2
     * 
     * @return
     */
    public boolean motor2Bricked() {
        double current = intakeMotor.getStatorCurrent().getValueAsDouble();
        double error = 0.5;
        if (intakeMotor.getStatorCurrent().getValueAsDouble() < current - error) {
            System.out.println("motor2 is bricked");
            return true;
        }
        return false;
    }

    /**
     * checks if armMotor1 has reached target position
     * 
     * @return
     */
    public boolean reachedPos() {
        if (armMotor.getPosition().getValueAsDouble() == targetPos) {
            return true;
        }
        return false;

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
        if (armMotor.getRotorVelocity().getValueAsDouble() > 0) {
            return true;
        }
        return false;
    }

    public void updateValues() {
        statorCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        supplyCurrent = armMotor.getSupplyCurrent().getValueAsDouble();
        voltageArm = armMotor.getMotorVoltage().getValueAsDouble();
        voltageIntake = intakeMotor.getMotorVoltage().getValueAsDouble();

        statorCurrentLog.append(statorCurrent);
        supplyCurrentLog.append(supplyCurrent);
        voltageArmLog.append(voltageArm);
        voltageIntakeLog.append(voltageIntake);
    }

}
