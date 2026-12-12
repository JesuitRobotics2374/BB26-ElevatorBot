// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

/**
 * Constants for the {@link Arm}
 *
 * <p>Angle convention: 0 degrees is the arm held horizontal, positive is up. Motion Magic's
 * {@code Arm_Cosine} gravity feedforward assumes this convention -- it applies the full {@code kG}
 * at 0 degrees and none at +/-90, so the zero must be horizontal for gravity compensation to track
 * the real load.
 */
public final class ArmConstants {

  public final static double HOMING_VOLTAGE = -1.5;
  public final static double ARM_HOMING_SPIKE_CHANGE = 1.5;
  
  public final static double ARM_FAULT_SPIKE = 1.0;

  public final static double MIN_POS = 0.5;
  public final static double MAX_POS = 2.6;
  
  public final static double INTAKE_VOLTAGE = -4;
  public final static double OUTTAKE_VOLTAGE = 1;
  public static final double INTAKE_HOLD_VOLTAGE = -1.0; // Adjust experimentally

  public static final double MIN_PULSE_DISTANCE = 0.1;
}