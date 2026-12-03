package first.robot.mechanisms.vision;

import java.io.File;
import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.photonvision.*;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import first.robot.constants.VisionConstants;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.*;
import org.wpilib.system.Filesystem;

public class Camera {
    private PhotonCamera camera;
    private String cameraName;
    private Transform3d robotToCameraTransform;
    private PhotonPoseEstimator poseEstimator;
    private PhotonPipelineResult latestResult;

    private int disconnectCount;

    // Global field estimate constants
    private static final double MAX_ACCEPTED_POSE_AMBIGUITY = 0.2; // Maximum pose ambiguity to accept a vision
                                                                   // measurement
    private static final double XY_STD_DEV_COEFFICIENT = 0.01; // Standard deviation coefficient for x and y position
    private static final double THETA_STD_DEV_COEFFICIENT = 0.03; // Standard deviation coefficient for rotation

    public Camera(String cameraName, Transform3d robotToCameraTransform) {
        this.camera = new PhotonCamera(cameraName);
        this.cameraName = cameraName;
        this.robotToCameraTransform = robotToCameraTransform;
        
        try {
            Path fieldPath = Filesystem.getDeployDirectory()
                    .toPath()
                    .resolve("Bunnybots-2026.json");
            
            Field field = Field.loadFromFile(fieldPath);

            if (field == null) {
                throw new IOException("Field layout is null after loading from file.");
            }
            if (field.getTags().isEmpty()) {
                throw new IOException("Field layout has no AprilTags after loading from file.");
            }
            
            this.poseEstimator = new PhotonPoseEstimator(
                    field,
                    robotToCameraTransform);

        } catch (IOException e) {
            System.err.println("Failed to load field layout for pose estimation.");
            e.printStackTrace();
        }

        System.out.println("INITIALIZED: " + cameraName);
    }

    public void updateResults() {
        if (!connected()) {
            disconnectCount++;

            if (disconnectCount % 50 == 0) {
                System.out.println(cameraName + " IS DISCONNECTED! (" + disconnectCount + " TICKS)");
            }

            latestResult = null;
            return; // Escape and set latestResult to null to avoid repeat values
        }

        disconnectCount = 0;

        List<PhotonPipelineResult> results = camera.getAllUnreadResults();

        if (results.isEmpty()) {
            latestResult = null; // If there are no results, set it to null
            return;
        }

        latestResult = results.getLast(); // Get the most recent result
    }

    public PoseEstimateValue getGlobalFieldPose() {
        if (latestResult == null || !latestResult.hasTargets()) {
            return null; // Return null if no targets or null result
        }

        // STRATEGY 1:
        Optional<EstimatedRobotPose> estimatedRobotPose = poseEstimator.estimateCoprocMultiTagPose(latestResult);

        if (estimatedRobotPose.isPresent()) {
            EstimatedRobotPose e = estimatedRobotPose.get();

            return new PoseEstimateValue(e.estimatedPose, e.timestampSeconds, calculateStdDevs(e));
        }

        // STRATEGY 2:
        estimatedRobotPose = poseEstimator.estimateLowestAmbiguityPose(latestResult);

        if (estimatedRobotPose.isPresent()) {
            EstimatedRobotPose e = estimatedRobotPose.get();

            return new PoseEstimateValue(e.estimatedPose, e.timestampSeconds, calculateStdDevs(e));
        }

        return null;
    }

    private Matrix<N3, N1> calculateStdDevs(EstimatedRobotPose e) {
        List<PhotonTrackedTarget> targets = e.targetsUsed;

        Matrix<N3, N1> estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE); // Default to
                                                                                                           // max values
        int numTags = 0;
        double avgDist = 0.0;

        // Count valid tags and compute average distance
        for (var tgt : targets) {
            if (tgt.getPoseAmbiguity() > MAX_ACCEPTED_POSE_AMBIGUITY) {
                continue; // Skip tags with high ambiguity
            }

            var tagPose = poseEstimator.getFieldTags().getTagPose(tgt.getFiducialId());

            if (tagPose.isEmpty()) {
                continue; // Skip if tag pose is not found
            }

            numTags++;
            avgDist += tagPose.get().toPose2d().getTranslation()
                    .getDistance(e.estimatedPose.toPose2d().getTranslation());
        }

        if (numTags == 0) {
            return estStdDevs; // No valid tags, return default values
        }

        avgDist /= numTags; // Average distance to valid tags

        if (numTags == 1 && avgDist > 4) {
            return estStdDevs; // Only one tag and it's far away, return default values
        }

        double xyStdDev = XY_STD_DEV_COEFFICIENT * Math.pow(avgDist, 2) / Math.pow(numTags, 2); // Standard deviation
                                                                                                // for x and y
        double thetaStdDev = THETA_STD_DEV_COEFFICIENT * Math.pow(avgDist, 2) / Math.pow(numTags, 2); // Standard
                                                                                                      // deviation for
                                                                                                      // rotation

        estStdDevs = VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev);

        return estStdDevs;
    }

    public ArrayList<Integer> getVisibleTagIDs() {
        ArrayList<Integer> visibleTagIDs = new ArrayList<>();

        if (latestResult == null || !latestResult.hasTargets()) {
            return visibleTagIDs; // No valid result
        }

        for (PhotonTrackedTarget target : latestResult.getTargets()) {
            if (visibleTagIDs.contains(target.getFiducialId())) {
                continue; // Skip targets without fiducial IDs
            }

            visibleTagIDs.add(target.getFiducialId());
        }

        return visibleTagIDs;
    }

    public Pose3d getTagRelativeToBot(int tagID) {
        if (latestResult == null || !latestResult.hasTargets()) {
            return null; // No valid result
        }

        for (PhotonTrackedTarget target : latestResult.getTargets()) {
            if (target.getFiducialId() == tagID) {
                Transform3d cameraToTarget = target.getBestCameraToTarget();

                return adjustPose(cameraToTarget);
            }
        }

        return null;
    }

    private Pose3d adjustPose(Transform3d rawPose) {
        if (rawPose == null) {
            return null;
        }

        Transform3d adjustedPose = robotToCameraTransform.plus(rawPose); // Adjust the pose based on the camera's
                                                                         // position relative to the robot

        return new Pose3d(adjustedPose.getTranslation(), adjustedPose.getRotation());
    }

    public boolean connected() {
        return camera.isConnected();
    }
}