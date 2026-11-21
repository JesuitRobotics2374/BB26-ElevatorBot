// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import com.ctre.phoenix6.CANBus;

/** Add your docs here. */
public final class Devices {

    private Devices(){}

    // change later
    public static final int ELEVATOR_MOTOR_1_ID = 31; 
    public static final int ELEVATOR_MOTOR_2_ID = 32;
    public static final CANBus CANBUS_0 = new CANBus("can_s0");
    
}
