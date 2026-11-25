package first.robot.mechanisms;

import first.robot.constants.Devices;
import first.robot.Robot;
import first.robot.constants.ArmConstants;
import first.robot.constants.Configs;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.signals.NeutralModeValue;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.units.measure.Time;

public class ArmMechanism implements Mechanism {

    private TalonFXS armMotor;

    private double targetPos; // target arm Position (placeholder)
    private boolean isIntaking; // Whether arm is intaking or not
    private double currentPosition; // the position of the arm currently

    public final DoubleLogEntry voltageArmLog;

    public final DoubleLogEntry statorCurrentLog;
    public final DoubleLogEntry supplyCurrentLog;

    private double statorCurrent; // stator current of elevator motors, updated periodically
    private double supplyCurrent; // supply current of elevator motors, updated periodically
    private double voltageArm; // voltage of elevator motors, updated periodically

    public ArmMechanism() {
        this.armMotor = new TalonFXS(Devices.ARM_MOTOR_ID, Devices.CANBUS_s1);

        TalonFXSConfiguration armConfiguration = Configs.getArmConfiguration();
        TalonFXConfiguration intakeConfiguration = Configs.getIntakeConfiguration();
        armMotor.getConfigurator().apply(armConfiguration);
        armMotor.configNeutralMode(NeutralModeValue.Brake);
        
        var log = Robot.dataLog;

        voltageArmLog = new DoubleLogEntry(log, "voltage/log");

        statorCurrentLog = new DoubleLogEntry(log, "stator/log");
        supplyCurrentLog = new DoubleLogEntry(log, "supply/log");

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
            targetPos = newPos;
            
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request);
            coroutine.waitUntil(() -> atPosition(targetPos)); // framework

            return;
        })
                .named("Move Forward");
    }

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
        public Command findMax() {
        double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        double spikeChange = 1.0;
        return run(coroutine -> {
            armMotor.setVoltage(-ArmConstants.HOMING_VOLTAGE);

            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));
            armMotor.setPosition(0.0);

            armMotor.setVoltage(0.0);
            System.out.println("Max Height (rotations): " + armMotor.getPosition());
            coroutine.park();
        })
        .named("Find Max");
    }

    private boolean atPosition(double newPos) {
        return Math.abs(armMotor.getPosition().getValueAsDouble() - newPos) <= 0.4;
    }

    public boolean isStalled(double initialCurrent, double spikeChange) {
        double error = 0.05;
        boolean isStalled1 = armMotor.getStatorCurrent().getValueAsDouble() - initialCurrent >= spikeChange
                && Math.abs(armMotor.getVelocity().getValueAsDouble()) <= error;
        return isStalled1;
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

    private int clock;
    public void updateAll() {
        currentPosition = armMotor.getPosition().getValueAsDouble();

        statorCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        supplyCurrent = armMotor.getSupplyCurrent().getValueAsDouble();
        voltageArm = armMotor.getMotorVoltage().getValueAsDouble();

        statorCurrentLog.append(statorCurrent);
        supplyCurrentLog.append(supplyCurrent);
        voltageArmLog.append(voltageArm);
    }
}