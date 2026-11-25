// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import com.ctre.phoenix6.CANBus;

/** Add your docs here. */
public final class Devices {
    public static final CANBus CANBUS_s0 = new CANBus("can_s0");
    public static final CANBus CANBUS_s1 = new CANBus("can_s1");

    public static final int ELEVATOR_MOTOR_1_ID = 31; 
    public static final int ELEVATOR_MOTOR_2_ID = 32;

    public static final int ARM_MOTOR_ID = 42; //
    
    public static final int CANRANGE_ID = 41; // ID for the CAN range sensor
    public static final int INTAKE_MOTOR_ID = 43; // ID for the intake motor
}