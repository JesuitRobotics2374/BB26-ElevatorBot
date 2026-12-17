package first.robot.mechanisms.drive;

import static org.wpilib.units.Units.MetersPerSecond;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.utility.LinearPath;

import first.robot.constants.DriveConstants;
import first.robot.constants.TunerConstants;
import first.robot.constants.TunerConstants.TunerSwerveDrivetrain;
import first.robot.mechanisms.vision.PoseEstimateValue;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/**
 * Class that extends the Phoenix 6 SwerveDrivetrain class and implements
 * Subsystem so it can easily be used in command-based projects.
 */
public class DriveMechanism extends TunerSwerveDrivetrain implements Mechanism {
    private static final double kSimLoopPeriod = 0.005; // 5 ms
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;

    /* Blue alliance sees forward as 0 degrees (toward red alliance wall) */
    private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.ZERO;
    /* Red alliance sees forward as 180 degrees (toward blue alliance wall) */
    private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;
    /* Keep track if we've ever applied the operator perspective before or not */
    private boolean m_hasAppliedOperatorPerspective = false;

    public final PoseEstimator estimator;
    private final Field2d driveField = new Field2d();

    private List<PoseEstimateValue> globalEstimates;
    double timeSinceLastEstimatorUpdate;

    /**
     * Constructs the swerve drivetrain and initializes its estimator and periodic updates.
     */
    public DriveMechanism(
            SwerveDrivetrainConstants drivetrainConstants,
            SwerveModuleConstants<?, ?, ?>... modules) {
        super(drivetrainConstants, modules);

        if (Utils.isSimulation()) {
            startSimThread();
        }

        double driveCurrentLimit = DriveConstants.DEFAULT_DRIVE_CURRENT;
        double steerCurrentLimit = DriveConstants.DEFAULT_STEER_CURRENT;

        setDriveCurrentLimit(driveCurrentLimit, driveCurrentLimit / 0.65);
        setSteerCurrentLimit(steerCurrentLimit, steerCurrentLimit / 0.65);

        estimator = new PoseEstimator(getKinematics(), getGyroscopeRotation(), getSwerveModulePositions(),
                new Pose2d());
        globalEstimates = new ArrayList<PoseEstimateValue>();

        Scheduler.getDefault().addPeriodic(() -> updateLocation());
        Scheduler.getDefault().addPeriodic(() -> applyPerspective());

        Telemetry.log("Field", driveField);

        System.out.println("INITIALIZED: DRIVETRAIN");
    }

    /** Starts the simulation update thread for drivetrain state. */
    private void startSimThread() {
        m_lastSimTime = Utils.getCurrentTimeSeconds();

        /* Run simulation at a faster rate so PID gains behave more reasonably */
        m_simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - m_lastSimTime;
            m_lastSimTime = currentTime;

            /* use the measured time delta, get battery voltage from WPILib */
            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        m_simNotifier.startPeriodic(kSimLoopPeriod);
    }

    /**
     * Creates a command that continuously applies the supplied swerve request.
     *
     * @param requestSupplier supplies the swerve control request
     * @return command that applies the supplied request
     */
    public Command applyRequest(Supplier<SwerveRequest> requestSupplier) {
        System.out.println("DEFAULT DRIVE RUNNING");
        return runRepeatedly(() -> this.setControl(requestSupplier.get()))
                .withPriority(1).named("Apply Drive Request");
    }

    /** Updates odometry and field telemetry, and applies the best available vision estimate. */
    private void updateLocation() {
        estimator.odometryUpdate(getGyroscopeRotation(), getSwerveModulePositions());

        timeSinceLastEstimatorUpdate = Utils.getCurrentTimeSeconds();

        PoseEstimateValue bestEstimate = null;
        double lowestScore = Double.MAX_VALUE;

        if (globalEstimates != null) {
            for (PoseEstimateValue estimate : globalEstimates) {
                if (estimate == null) {
                    continue;
                }

                Matrix<N3, N1> s = estimate.standardDeviations;

                double score = s.get(0, 0) * s.get(0, 0) + // x
                        s.get(1, 0) * s.get(1, 0) + // y
                        0.5 * s.get(2, 0) * s.get(2, 0); // theta (less important)

                if (score < lowestScore) {
                    lowestScore = score;
                    bestEstimate = estimate;
                }
            }
        }

        if (bestEstimate != null) {
            addVisionMeasurement(
                    bestEstimate.estimatedPose.toPose2d(),
                    bestEstimate.timestampSeconds,
                    bestEstimate.standardDeviations);

            estimator.visionUpdate(
                    bestEstimate.estimatedPose.toPose2d(),
                    bestEstimate.timestampSeconds,
                    bestEstimate.standardDeviations);

            timeSinceLastEstimatorUpdate = Utils.getCurrentTimeSeconds();
        }

        driveField.setRobotPose(estimator.getEstimatedPose());
        Telemetry.log("Field", driveField);
    }

    /**
     * Drives to a target pose while following a generated linear path.
     *
     * @param poseSupplier supplies the target field pose
     * @param speedMult scales the maximum path velocity
     * @param driverOverride ends the command when the driver takes control
     * @param disableRotation prevents the command from controlling robot heading
     * @param stopOffset stops this distance short of the target
     * @return command that drives to the supplied pose
     */
    public Command driveToPose(
            Supplier<Pose2d> poseSupplier,
            double speedMult,
            BooleanSupplier driverOverride,
            boolean disableRotation,
            double stopOffset) {

        return run(coroutine -> {
            // Capture the position once.
            Pose2d detectedGoal = poseSupplier.get();

            if (detectedGoal == null) {
                System.out.println("No target detected, aborting driveToPose");
                return;
            }

            Pose2d startPose = estimator.getEstimatedPose();
            
            // Default to the actual target position
            Translation2d stoppingPosition = detectedGoal.getTranslation();

            if (stopOffset > 0) {
                Translation2d robotToTarget = detectedGoal.getTranslation()
                        .minus(startPose.getTranslation());

                double distanceToTarget = robotToTarget.getNorm();
                double stoppingDistance = Math.max(0.0, distanceToTarget - stopOffset);

                if (distanceToTarget > 1e-6) {
                    stoppingPosition = startPose.getTranslation().plus(
                            robotToTarget.div(distanceToTarget).times(stoppingDistance));
                }
            }

            Pose2d activeGoal = new Pose2d(
                    stoppingPosition,
                    disableRotation ? startPose.getRotation() : detectedGoal.getRotation());

            LinearPath path = new LinearPath(
                    new TrapezoidProfile.Constraints(
                            TunerConstants.kSpeedAt12Volts.in(MetersPerSecond) * speedMult,
                            5),
                    new TrapezoidProfile.Constraints(Math.PI, 2.0 * Math.PI));

            PIDController xController = new PIDController(8.0, 1.0, 0.25);
            PIDController yController = new PIDController(6.0, 1.0, 0.25);
            PIDController headingController = new PIDController(5.0, 1.0, 0.25);

            headingController.enableContinuousInput(-Math.PI, Math.PI);

            ChassisVelocities startVelocity = getFieldVelocity();
            LinearPath.State startState = new LinearPath.State(startPose, startVelocity);
            double startTime = Utils.getCurrentTimeSeconds();

            SwerveRequest.ApplyFieldVelocity driveRequest = new SwerveRequest.ApplyFieldVelocity()
                    .withForwardPerspective(
                            SwerveRequest.ForwardPerspectiveValue.BlueAlliance)
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
            
            System.out.println("Driving to pose: " + activeGoal + " from " + startPose);

            do {
                double t = Utils.getCurrentTimeSeconds() - startTime;

                LinearPath.State setpoint = path.calculate(t, startState, activeGoal);
                Pose2d measuredPose = estimator.getEstimatedPose();
                ChassisVelocities feedforward = setpoint.velocity;

                double vx = feedforward.vx
                        + xController.calculate(measuredPose.getX(), setpoint.pose.getX());

                double vy = feedforward.vy
                        + yController.calculate(measuredPose.getY(), setpoint.pose.getY());

                double omega = disableRotation
                        ? 0.0
                        : feedforward.omega
                                + headingController.calculate(
                                        measuredPose.getRotation().getRadians(),
                                        setpoint.pose.getRotation().getRadians());

                setControl(driveRequest.withVelocity(
                        new ChassisVelocities(vx, vy, omega)));

                coroutine.yield();

            } while (!path.isFinished(
                    Utils.getCurrentTimeSeconds() - startTime)
                    && !driverOverride.getAsBoolean());

            setControl(new SwerveRequest.Idle());
        })
                .whenCanceled(() -> setControl(new SwerveRequest.Idle()))
                .withPriority(5)
                .named("Drive To Pose");
    }

    /**
     * Creates a drive-to-pose command targeting the nearest pose in the supplied array.
     *
     * @param poses candidate target poses
     * @param speedMult scales the maximum path velocity
     * @param driverOverride ends the command when the driver takes control
     * @param disableRotation prevents the command from controlling robot heading
     * @param stopOffset stops this distance short of the target
     * @return command that drives to the nearest target pose
     */
    public Command driveToNearestPose(Pose2d[] poses, double speedMult, BooleanSupplier driverOverride,
            boolean disableRotation, double stopOffset) {
        return driveToPose(() -> {
            Pose2d currentPose = estimator.getEstimatedPose();

            Pose2d nearestPose = null;
            double nearestDistance = Double.MAX_VALUE;

            for (Pose2d pose : poses) {
                double distance = currentPose.getTranslation()
                        .getDistance(pose.getTranslation());

                if (distance < nearestDistance) {
                    nearestDistance = distance;
                    nearestPose = pose;
                }
            }

            return nearestPose;
        }, speedMult, driverOverride, disableRotation, stopOffset);
    }

    /**
     * Returns a target pose offset backward from the target by the robot's forward direction.
     *
     * @param target target field pose
     * @param robotPose current robot pose
     * @param distance offset distance in meters
     * @return pose translated along the robot's heading
     */
    public Pose2d offsetPoseFromRobot(Pose2d target, Pose2d robotPose, double distance) {
        Translation2d offset = new Translation2d(
                distance * Math.cos(robotPose.getRotation().getRadians()),
                distance * Math.sin(robotPose.getRotation().getRadians()));

        return new Pose2d(
                target.getTranslation().minus(offset),
                target.getRotation());
    }

    /** Applies the alliance-specific operator forward direction to the drivetrain. */
    private void applyPerspective() {
        if (!m_hasAppliedOperatorPerspective || DriverStationBackend.isDisabled()) {
            DriverStationBackend.getAlliance().ifPresent(allianceColor -> {
                setOperatorForwardDirection(
                        allianceColor == Alliance.RED
                                ? kRedAlliancePerspectiveRotation
                                : kBlueAlliancePerspectiveRotation);
                m_hasAppliedOperatorPerspective = true;
            });
        }
    }

    /** Creates a command that seeds the drivetrain's field-centric origin. */
    public Command seedFieldCentricCommand() {
        m_hasAppliedOperatorPerspective = true;

        return run(coroutine -> {
            System.out.println("Seeding drivetrain");
            this.seedFieldCentric();
        })
                .withPriority(3)
                .named("Seed Drivetrain");
    }

    /**
     * Sets supply and stator current limits for all drive motors.
     *
     * @param supply supply current limit in amps
     * @param stator stator current limit in amps
     */
    public void setDriveCurrentLimit(double supply, double stator) {
        if (supply == -1) {
            return;
        }

        // 1. Get the existing configuration from the motor
        CurrentLimitsConfigs currentConfigs = new CurrentLimitsConfigs();

        for (int i = 0; i < 4; i++) {

            this.getModule(i).getDriveMotor().getConfigurator().refresh(currentConfigs);

            // 2. Modify only the specific fields you need
            currentConfigs.SupplyCurrentLimit = supply;
            currentConfigs.SupplyCurrentLimitEnable = true;
            currentConfigs.StatorCurrentLimit = stator;
            currentConfigs.StatorCurrentLimitEnable = true;

            // 3. Apply the updated object back to the motor
            this.getModule(i).getDriveMotor().getConfigurator().apply(currentConfigs);
        }
    }

    /**
     * Sets supply and stator current limits for all steer motors.
     *
     * @param supply supply current limit in amps
     * @param stator stator current limit in amps
     */
    public void setSteerCurrentLimit(double supply, double stator) {
        if (supply == -1) {
            return;
        }

        // 1. Get the existing configuration from the motor
        CurrentLimitsConfigs currentConfigs = new CurrentLimitsConfigs();

        for (int i = 0; i < 4; i++) {
            this.getModule(i).getSteerMotor().getConfigurator().refresh(currentConfigs);

            // 2. Modify only the specific fields you need
            currentConfigs.SupplyCurrentLimit = supply;
            currentConfigs.SupplyCurrentLimitEnable = true;
            currentConfigs.StatorCurrentLimit = stator;
            currentConfigs.StatorCurrentLimitEnable = true;

            // 3. Apply the updated object back to the motor
            this.getModule(i).getSteerMotor().getConfigurator().apply(currentConfigs);
        }
    }

    /** Returns the drivetrain's measured gyroscope rotation. */
    private Rotation2d getGyroscopeRotation() {
        return Rotation2d.fromDegrees(getState().Pose.getRotation().getDegrees());
    }

    /** Returns the robot-relative chassis velocity from the module states. */
    public ChassisVelocities getChassisVelocity() {
        return getKinematics().toChassisVelocities(getState().ModuleVelocities);
    }

    /** Returns the chassis velocity converted to field-relative coordinates. */
    public ChassisVelocities getFieldVelocity() {
        return getChassisVelocity().toFieldRelative(getGyroscopeRotation());
    }

    /** Returns the measured position of each swerve module. */
    private SwerveModulePosition[] getSwerveModulePositions() {
        SwerveModulePosition[] smp = new SwerveModulePosition[4];
        @SuppressWarnings("rawtypes")
        SwerveModule[] sms = getModules();
        for (int i = 0; i < 4; i++) {
            smp[i] = sms[i].getPosition(false);
        }
        return smp;
    }

    /** Supplies the latest global vision estimates to the drivetrain update loop. */
    public void passGlobalEstimates(List<PoseEstimateValue> estimates) {
        globalEstimates = estimates;
    }
}