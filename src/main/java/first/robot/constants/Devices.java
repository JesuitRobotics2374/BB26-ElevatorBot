// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import com.ctre.phoenix6.CANBus;

/** Add your docs here. */
public class Devices {
    public static final int ARM_MOTOR_1_ID = 51; //
    public static final int ARM_MOTOR_2_ID = 52; // forwards and backwards motion of the arm

    public static final String CANBUS_NAME = "FastFD";
    public static final CANBus CANBUS = new CANBus(CANBUS_NAME);
}
