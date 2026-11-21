// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import static org.wpilib.units.Units.Degrees;

import first.robot.mechanisms.ArmMechanism;
import org.wpilib.units.measure.Angle;

/**
 * Constants for the {@link Arm}
 *
 * <p>Angle convention: 0 degrees is the arm held horizontal, positive is up. Motion Magic's
 * {@code Arm_Cosine} gravity feedforward assumes this convention -- it applies the full {@code kG}
 * at 0 degrees and none at +/-90, so the zero must be horizontal for gravity compensation to track
 * the real load.
 */
public final class ArmConstants {
  private ArmConstants() {}

  public final static double HOMING_VOLTAGE = 1;

  public final static double MIN_POS = -1000000; //CHANGE LATER
  public final static double MAX_POS = 1000000;

  public final static double INTAKE_SPEED = 0.5;
}
