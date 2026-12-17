package first.robot.mechanisms;

import first.robot.constants.Devices;
import first.robot.Robot;
import first.robot.constants.ArmConstants;
import first.robot.constants.Configs;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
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
    public final DoubleLogEntry voltageArmLog;

    public final DoubleLogEntry statorCurrentLog;
    public final DoubleLogEntry supplyCurrentLog;

    private double statorCurrent; // stator current of elevator motors, updated periodically
    private double supplyCurrent; // supply current of elevator motors, updated periodically
    private double voltageArm; // voltage of elevator motors, updated periodically

    /** Constructs the arm mechanism and initializes the motor and logging entries. */
    public ArmMechanism() {
        this.armMotor = new TalonFXS(Devices.ARM_MOTOR_ID, Devices.CANBUS_s1);

        TalonFXSConfiguration armConfiguration = Configs.getArmConfiguration();
        armMotor.getConfigurator().apply(armConfiguration);
        armMotor.configNeutralMode(NeutralModeValue.Brake);

        var log = Robot.dataLog;

        voltageArmLog = new DoubleLogEntry(log, "voltage/log");

        statorCurrentLog = new DoubleLogEntry(log, "stator/log");
        supplyCurrentLog = new DoubleLogEntry(log, "supply/log");
    }

    /**
     * Creates a command that continuously moves to and holds the target position.
     *
     * @return command that holds the arm position
     */
    public Command holdPosition() {
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));
            
            coroutine.yield();
        }).named("Hold Arm Position");
    }

    /**
     * Creates a command that moves the arm to an absolute clamped position.
     *
     * @param newPos target arm position
     * @return command that moves the arm
     */
    public Command moveToPosition(double newPos) {
        return run(coroutine -> {
            targetPos = Math.clamp(newPos, ArmConstants.MIN_POS, ArmConstants.MAX_POS);

            System.out.println("[ARM] Moving to position: " + targetPos);

            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request);

            double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();

            coroutine.waitUntil(() -> atPosition(targetPos)
                    || isStalled(initialCurrent, ArmConstants.ARM_FAULT_SPIKE));

            System.out.println("[ARM] Finished moving to: " + targetPos);
            System.out.println("[ARM] Final position: " + getCurrentPosition());

            return;
        }).named("Move Arm To Position");
    }

    /**
     * Creates a command that changes the arm position by a relative offset.
     *
     * @param delta position change in mechanism units
     * @return command that changes the arm position
     */
    public Command changePosition(double delta) {
        return run(coroutine -> {
            double startingPosition = getCurrentPosition();

            targetPos = Math.clamp(
                    startingPosition + delta,
                    ArmConstants.MIN_POS,
                    ArmConstants.MAX_POS);

            System.out.println("[ARM] Changing position from " + startingPosition
                    + " to " + targetPos);

            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor.setControl(m_request.withEnableFOC(true).withOverrideBrakeDurNeutral(true));

            double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();

            coroutine.waitUntil(() -> atPosition(targetPos)
                    || isStalled(initialCurrent, ArmConstants.ARM_FAULT_SPIKE));

            System.out.println("[ARM] Finished changing position.");
            System.out.println("[ARM] Final position: " + getCurrentPosition());

            return;
        }).named("Change Arm Position");
    }

    /** Returns a command that drives the arm into its zero-position limit. */
    public Command zeroArm() {
        return run(coroutine -> {
            double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();
            double spikeChange = ArmConstants.ARM_HOMING_SPIKE_CHANGE;

            System.out.println("[ARM] Starting zeroing.");
            System.out.println("[ARM] Initial position: " + getCurrentPosition());
            System.out.println("[ARM] Initial current: " + initialCurrent);

            armMotor.setVoltage(ArmConstants.HOMING_VOLTAGE);

            try {
                Thread.sleep(50);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return;
            }
            coroutine.waitUntil(
                    () -> isStalled(initialCurrent, spikeChange),
                    Time.ofBaseUnits(1, Seconds));

            System.out.println("[ARM] Stall detected.");
            System.out.println("[ARM] Position before zero: " + getCurrentPosition());

            armMotor.setPosition(0.0);
            targetPos = 0.0;
            armMotor.setVoltage(0.0);

            System.out.println("[ARM] Zeroing complete.");
            System.out.println("[ARM] Final position: " + getCurrentPosition());

            return;
        }).named("Zero Arm");
    }

    /**
     * Creates a command that raises the arm until a stall is detected.
     *
     * @return command used to determine the arm's maximum position
     */
    public Command findMax() {
        double initialCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        double spikeChange = ArmConstants.ARM_HOMING_SPIKE_CHANGE;
        return run(coroutine -> {
            armMotor.setVoltage(-ArmConstants.HOMING_VOLTAGE);

            coroutine.waitUntil(() -> isStalled(initialCurrent, spikeChange), Time.ofBaseUnits(3, Seconds));

            armMotor.setVoltage(0.0);
            System.out.println("Max Position (rotations): " + armMotor.getPosition());
            coroutine.park();
        })
                .named("Find Arm Max");
    }

    /**
     * Checks whether the arm is at the specified position.
     *
     * @param newPos target position to check
     * @return true if the arm is within the accepted position tolerance
     */
    private boolean atPosition(double newPos) {
        return Math.abs(armMotor.getPosition().getValueAsDouble() - newPos) <= 0.05;
    }

    /**
     * Checks whether the arm motor is stalled compared with its initial current.
     *
     * @param initialCurrent current measured before motion began
     * @param spikeChange current increase that indicates stalling
     * @return true if the arm is stalled
     */
    public boolean isStalled(double initialCurrent, double spikeChange) {
        double error = 0.05;
        boolean isStalled1 = armMotor.getStatorCurrent().getValueAsDouble() - initialCurrent >= spikeChange
                && Math.abs(armMotor.getVelocity().getValueAsDouble()) <= error;

        if (isStalled1) {
            System.out.println("Arm Stalled");
        }

        return isStalled1;
    }

    /**
     * Sets and returns the target arm position.
     *
     * @param getNewTargetPos new target position
     * @return resulting target position
     */
    public double getTargetPos(double getNewTargetPos) {
        return targetPos = getNewTargetPos;
    }

    /** Returns the arm motor's current position. */
    public double getCurrentPosition() {
        return armMotor.getPosition().getValueAsDouble();
    }

    /** Returns the arm motor's current velocity. */
    public double getVelocity() {
        return armMotor.getVelocity().getValueAsDouble();
    }

    /** Updates arm current and voltage measurements and appends them to the data log. */
    public void updateAll() {
        statorCurrent = armMotor.getStatorCurrent().getValueAsDouble();
        supplyCurrent = armMotor.getSupplyCurrent().getValueAsDouble();
        voltageArm = armMotor.getMotorVoltage().getValueAsDouble();

        statorCurrentLog.append(statorCurrent);
        supplyCurrentLog.append(supplyCurrent);
        voltageArmLog.append(voltageArm);
    }
}