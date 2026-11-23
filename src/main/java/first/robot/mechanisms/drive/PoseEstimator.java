// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms.drive;

import org.wpilib.epilogue.Logged;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.*;

@Logged
public class PoseEstimator {
  private final SwerveDrivePoseEstimator poseEstimator;
  
  protected PoseEstimator(SwerveDriveKinematics kinematics, Rotation2d gyroAngle, SwerveModulePosition[] modulePositions, Pose2d initialPose) {
    poseEstimator = new SwerveDrivePoseEstimator(kinematics, gyroAngle, modulePositions, initialPose);
  }

  /**
   * Updates the pose estimator with the current gyro heading and swerve module positions.
   *
   * @param gyroHeading The current gyro heading
   * @param modulePositions The current module positions
   */
  protected void odometryUpdate(Rotation2d gyroHeading, SwerveModulePosition... modulePositions) {
    poseEstimator.update(gyroHeading, modulePositions);
  }

  /**
   * Updates the pose estimator with a vision measurement.
   *
   * @param estimatedPose The estimated pose from vision
   * @param timestamp The timestamp of the vision measurement
   */
  protected void visionUpdate(Pose2d estimatedPose, double timestamp, Matrix<N3, N1> stdDevs) {
    poseEstimator.addVisionMeasurement(estimatedPose, timestamp, stdDevs);
  }

  /**
   * Returns the current estimated pose of the robot.
   *
   * @return The current estimated pose
   */
  public Pose2d getEstimatedPose() {
    return poseEstimator.getEstimatedPosition();
  }
}