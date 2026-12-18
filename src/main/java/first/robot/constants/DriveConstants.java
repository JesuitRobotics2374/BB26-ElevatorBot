// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.constants;

import static org.wpilib.units.Units.*;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

public final class DriveConstants {
        public static final double DEFAULT_DRIVE_CURRENT = 50;
        public static final double DEFAULT_STEER_CURRENT = 30;

        public static final double MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
        public static final double MAX_ANGULAR_RATE = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

        public static final double TRANSLATION_DEADBAND = 0.1;
        public static final double ROTATION_DEADBAND = 0.1;

        public static final SwerveRequest.FieldCentric DRIVE_REQUEST = new SwerveRequest.FieldCentric()
                        .withDeadband(MAX_SPEED * 0.1).withRotationalDeadband(MAX_ANGULAR_RATE * 0.1) // Add a 10%
                                                                                                      // deadband
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive
                                                                                 // motors

        public static final double BANNED_POSE_DISTANCE_THRESHOLD = 0.85; // in meters

        public static final Pose2d[] slowPoses = {
                        new Pose2d(-6.71, 0.0127, new Rotation2d(Math.PI)), // TAG 1
                        new Pose2d(-3.978999, 3.543301, new Rotation2d(Math.PI)), // TAG 2
                        new Pose2d(0.0127, 2.950499, new Rotation2d(Math.PI / 2)), // TAG 3
                        new Pose2d(3.978999, 3.543301, new Rotation2d(0)), // TAG 4
                        new Pose2d(6.71, 0.0127, new Rotation2d(0)), // TAG 5
                        new Pose2d(3.978999, -3.543301, new Rotation2d(0)), // TAG 6
                        new Pose2d(-0.0127, -2.950499, new Rotation2d(-Math.PI / 2)), // TAG 7
                        new Pose2d(-3.978999, -3.543301, new Rotation2d(Math.PI)), // TAG 8
        };

        public static final Pose2d[] fastPoses = {
                        new Pose2d(-6.3, 0.0127, new Rotation2d(Math.PI)), // TAG 1
                        new Pose2d(-3.568999, 3.543301, new Rotation2d(Math.PI)), // TAG 2
                        new Pose2d(0.0127, 2.540499, new Rotation2d(Math.PI / 2)), // TAG 3
                        new Pose2d(3.568999, 3.543301, new Rotation2d(0)), // TAG 4
                        new Pose2d(6.3, 0.0127, new Rotation2d(0)), // TAG 5
                        new Pose2d(3.568999, -3.543301, new Rotation2d(0)), // TAG 6
                        new Pose2d(-0.0127, -2.540499, new Rotation2d(-Math.PI / 2)), // TAG 7
                        new Pose2d(-3.568999, -3.543301, new Rotation2d(Math.PI)), // TAG 8
        };

        public static final Pose2d redLeftStartPose = new Pose2d(3.568999, -3.543301, new Rotation2d(0)); // TAG 6
        public static final Pose2d blueLeftStartPose = new Pose2d(-3.568999, 3.543301, new Rotation2d(Math.PI)); // TAG 2

        public static final Pose2d redCenterStartPose = new Pose2d(6.3, 0.0127, new Rotation2d(0)); // TAG 5
        public static final Pose2d blueCenterStartPose = new Pose2d(-6.3, 0.0127, new Rotation2d(Math.PI)); // TAG 1

        public static final Pose2d redRightStartPose = new Pose2d(3.568999, 3.543301, new Rotation2d(0)); // TAG 4
        public static final Pose2d blueRightStartPose = new Pose2d(-3.568999, -3.543301, new Rotation2d(Math.PI)); // TAG 8

        public static Pose2d redRightSecondPose = new Pose2d(0, 0, new Rotation2d(0)); // TAG 4 but offset
        public static Pose2d blueRightSecondPose = new Pose2d(-3.28, -1.39, new Rotation2d(0)); // TAG 8 but offset
}
