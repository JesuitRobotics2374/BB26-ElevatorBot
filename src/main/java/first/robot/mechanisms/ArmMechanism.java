package first.robot.mechanisms;

import first.robot.constants.Devices;
import first.robot.constants.ArmConfigs;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;


import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.telemetry.Telemetry;




public class ArmMechanism implements Mechanism {

    
    

    private TalonFX armMotor1;
    private TalonFX armMotor2;    

    
    private double targetPos; //target arm Position (placeholder)
    private boolean isIntaking; // Whether arm is intaking or not
    private double currentPosition;  // the position of the arm currently

    //private Telemetry logger;

    public ArmMechanism() {
        this.armMotor1 = new TalonFX(Devices.ARM_MOTOR_1_ID,Devices.CANBUS);
        this.armMotor2 = new TalonFX(Devices.ARM_MOTOR_2_ID,Devices.CANBUS);

        TalonFXConfiguration armConfiguration = ArmConfigs.getArmConfiguration();
        armMotor1.getConfigurator().apply(armConfiguration);
        armMotor1.configNeutralMode(NeutralModeValue.Brake);
        armMotor2.getConfigurator().apply(armConfiguration);
        armMotor2.configNeutralMode(NeutralModeValue.Brake);

    }
    

    /**
     * moves to the desired position and return, changes the setpoint (blocking)
     * @param newPos
     * @return
    */
    public Command moveToPosition(double newPos) {
            newPos = targetPos;
        return run(coroutine -> {
                MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
                armMotor1.setControl(m_request);
                coroutine.waitUntil(() -> currentPosition == targetPos); // newPos
            
            })
            .whenCanceled(() -> armMotor1.setPosition(targetPos)) 
            .named("Move Forward");
    }

    /**
     * default command, always moves to setPoint and holds there (nonblocking
     * @return
     */
    public Command holdPosition() {
        return run(coroutine -> {
                MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
                armMotor1.setControl(m_request);
                coroutine.yield();
            
            })
            .whenCanceled(() -> armMotor1.setPosition(targetPos)) 
            .named("Hold Position");
    }

    /**
     * finding minimum arm position
     * @return
     */
    public Command zeroArm() {
        double Armcurrent = armMotor1.getStatorCurrent().getValueAsDouble();
        double difference = 2.0; 
        return run(coroutine -> {
            while(Armcurrent > armMotor1.getStatorCurrent().getValueAsDouble() - difference){
                double targetPos = currentPosition;
                moveToPosition(targetPos);
            }
        })
        .named("Zero Arm"); 
    }

   /**
    * intake at a set speed
    * @return
   */
    public Command intake() {
        return run(coroutine -> {
            MotionMagicVoltage m_request = new MotionMagicVoltage(targetPos);
            armMotor2.setControl(m_request);
            coroutine.yield();
            coroutine.park();
        })
        .whenCanceled(() -> armMotor2.setPosition(targetPos))
        .named("intake");
    }
    /**
     * checks stator current of motor1
     * @return
     */
    public boolean motor1Bricked() {
        double current = armMotor1.getStatorCurrent().getValueAsDouble();
        double error = 0.5;
        if (armMotor1.getStatorCurrent().getValueAsDouble() < current - error ) {
            System.out.println("motor1 is bricked");
            return true;
        }
        return false;
    }

    /**
     * checks stator current of motor2
     * @return
    */
    public boolean motor2Bricked() {
        double current = armMotor2.getStatorCurrent().getValueAsDouble();
        double error = 0.5;
        if (armMotor2.getStatorCurrent().getValueAsDouble() < current - error ) {
            System.out.println("motor2 is bricked");
            return true;
        }
        return false;
    }

    /**
     * checks if armMotor1 has reached target position
     * @return
    */  
    public boolean reachedPos() {
                if(armMotor1.getPosition().getValueAsDouble() == targetPos) {
            return true;
        }
        return false;

    }

    /**
     * return target position
     * @param getNewTargetPos
     * @return
    */
    public double getTargetPos(double getNewTargetPos) {
        return targetPos = getNewTargetPos;
    }
    
    /**
     * return current position
     * @return
    */
    public double getCurrentPosition(){
        return armMotor1.getPosition().getValueAsDouble();
    }

    /**
     * return velocity get from the motor
     * @return
    */
    public double getVelocity(){
        return armMotor1.getVelocity().getValueAsDouble();
    }

    /**
     * return IsIntaking
     * @return
    */
    public boolean getIsIntaking(){
        if (armMotor1.getRotorVelocity().getValueAsDouble() > 0)
        {
            return true;
        }
            return false;
    }

    

 
  

    

   }
