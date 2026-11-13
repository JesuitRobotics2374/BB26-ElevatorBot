package first.robot.mechanisms;

import first.robot.constants.Devices;
import first.robot.Robot;
import first.robot.constants.ArmConfigs;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Voltage;
import org.wpilib.datalog.DataLog;
import org.wpilib.system.DataLogManager;

public class ArmMechanism implements Mechanism {

    private TalonFX armMotor1;
    private TalonFX armMotor2;

    private double targetPos; // target arm Position (placeholder)
    private boolean isIntaking; // Whether arm is intaking or not
    private double currentPosition; // the position of the arm currently

    public final DoubleLogEntry voltageLog1;
    public final DoubleLogEntry voltageLog2;

    public final DoubleLogEntry statorCurrentLog;
    public final DoubleLogEntry supplyCurrentLog;

    private double statorCurrent; // stator current of elevator motors, updated periodically
    private double supplyCurrent; // supply current of elevator motors, updated periodically
    private double voltageMotor1; // voltage of elevator motors, updated periodically
    private double voltageMotor2; // voltage of arm motor 2

    public ArmMechanism() {
        this.armMotor1 = new TalonFX(Devices.ARM_MOTOR_1_ID, Devices.CANBUS);
        this.armMotor2 = new TalonFX(Devices.ARM_MOTOR_2_ID, Devices.CANBUS);

        TalonFXConfiguration armConfiguration = ArmConfigs.getArmConfiguration();
        armMotor1.getConfigurator().apply(armConfiguration);
        armMotor1.configNeutralMode(NeutralModeValue.Brake);
        armMotor2.getConfigurator().apply(armConfiguration);
        armMotor2.configNeutralMode(NeutralModeValue.Brake);

        voltageLog1 = new DoubleLogEntry(null, "voltage/log");
        voltageLog2 = new DoubleLogEntry(null, "voltage/log");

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
            armMotor1.setControl(m_request);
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
            armMotor1.setControl(m_request);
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
        double armCurrent = armMotor1.getStatorCurrent().getValueAsDouble();
        double difference = 2.0;
        return run(coroutine -> {
            while (armCurrent > armMotor1.getStatorCurrent().getValueAsDouble() - difference) {//infinite loop
                double targetPos = currentPosition; 
                moveToPosition(targetPos);  // holding at same position?
                coroutine.waitUntil(() -> isStalled(armCurrent, difference)); 

            }
        })
                .named("Zero Arm");
    }

    /**
     * intake at a set speed
     * 
     * @return
     */
    public Command intake() {
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor2.setControl(m_request);
            coroutine.waitUntil(() -> currentPosition == targetPos); 
        })  
                .whenCanceled(() -> armMotor2.setPosition(targetPos))
                .named("intake");
    }

    public boolean isStalled(double armCurrent, double difference) {
        double error = 0.5;
        boolean isStalled1 = armMotor1.getStatorCurrent().getValueAsDouble() - armCurrent > difference 
                            && Math.abs(armMotor1.getVelocity().getValueAsDouble()) < error;
        boolean isStalled2 = armMotor2.getStatorCurrent().getValueAsDouble() - armCurrent > difference 
                            && Math.abs(armMotor2.getVelocity().getValueAsDouble()) < error;
        return isStalled1 || isStalled2;
    }

    /**
     * checks stator current of motor1
     * 
     * @return
     */
    public boolean motor1Bricked() {
        double current = armMotor1.getStatorCurrent().getValueAsDouble();
        double error = 0.5;
        if (armMotor1.getStatorCurrent().getValueAsDouble() < current - error) {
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
        double current = armMotor2.getStatorCurrent().getValueAsDouble();
        double error = 0.5;
        if (armMotor2.getStatorCurrent().getValueAsDouble() < current - error) {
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
        if (armMotor1.getPosition().getValueAsDouble() == targetPos) {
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
        return armMotor1.getPosition().getValueAsDouble();
    }

    /**
     * return velocity get from the motor
     * 
     * @return
     */
    public double getVelocity() {
        return armMotor1.getVelocity().getValueAsDouble();
    }

    /**
     * return IsIntaking
     * 
     * @return
     */
    public boolean getIsIntaking() {
        if (armMotor1.getRotorVelocity().getValueAsDouble() > 0) {
            return true;
        }
        return false;
    }

    public void updateValues() {
        statorCurrent = armMotor1.getStatorCurrent().getValueAsDouble();
        supplyCurrent = armMotor1.getSupplyCurrent().getValueAsDouble();
        voltageMotor1 = armMotor1.getMotorVoltage().getValueAsDouble();
        voltageMotor2 = armMotor2.getMotorVoltage().getValueAsDouble();

        statorCurrentLog.append(statorCurrent);
        supplyCurrentLog.append(supplyCurrent);
        voltageLog1.append(voltageMotor1);
        voltageLog2.append(voltageMotor2);
    }

}
