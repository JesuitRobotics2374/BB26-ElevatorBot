package first.robot.mechanisms.vision;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.photonvision.*;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.*;
import org.wpilib.system.Filesystem;

public class Camera {
    private PhotonCamera camera;
    private String cameraName;
    private Type cameraType; // Default to AprilTag detection

    private Transform3d robotToCameraTransform;
    private PhotonPoseEstimator poseEstimator;
    private PhotonPipelineResult latestResult;

    private int disconnectCount;

    // Global field estimate constants
    private static final double MAX_ACCEPTED_POSE_AMBIGUITY = 0.2; // Maximum pose ambiguity to accept a vision
                                                                   // measurement
    private static final double XY_STD_DEV_COEFFICIENT = 0.01; // Standard deviation coefficient for x and y position
    private static final double THETA_STD_DEV_COEFFICIENT = 0.03; // Standard deviation coefficient for rotation

    private int requestedPipelineIndex = -1;

    // Camera constants - FOR THE COLOR CAM ONLY
    private static final double IMAGE_WIDTH = 1280.0;
    private static final double IMAGE_HEIGHT = 800.0;
    private static final double VERTICAL_FOV_DEG = 48.04;

    // Camera intrinsics from calibration - FOR THE COLOR CAM ONLY
    private static final double FX = 894.64; // pixels
    private static final double FY = 897.66; // pixels

    private static final double OBJECT_HEIGHT_M = 0.4572; // meters

    // Enum for the type of object the camera detects
    public enum Type {
        APRIL_TAG,
        OBJECT,
        DISABLED // Skips the camera in all logic
    }

    public enum Pipeline {
        APRIL_TAG(0),
        BLUE_OBJECT(1),
        RED_OBJECT(2),
        BOTH_OBJECTS(3);

        public final int index;

        Pipeline(int index) {
            this.index = index;
        }
    }

    public Camera(String cameraName, Transform3d robotToCameraTransform, Type cameraType) {
        this.camera = new PhotonCamera(cameraName);
        this.cameraName = cameraName;
        this.robotToCameraTransform = robotToCameraTransform;
        this.cameraType = cameraType;

        if (cameraType == Type.DISABLED) {
            poseEstimator = null; // No pose estimator for disabled cameras

            System.out.println(cameraName + " is disabled.");
            return; // Skip initialization for disabled cameras
        }

        if (cameraType == Type.APRIL_TAG) {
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
        }

        if (cameraType == Type.APRIL_TAG) {
            camera.setPipelineIndex(Pipeline.APRIL_TAG.index);
            requestedPipelineIndex = Pipeline.APRIL_TAG.index;
        } else if (cameraType == Type.OBJECT) {
            camera.setPipelineIndex(getAllianceObjectPipeline().index);
            requestedPipelineIndex = getAllianceObjectPipeline().index;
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

        if (cameraType == Type.DISABLED) {
            latestResult = null; // Skip processing for disabled cameras
            return;
        }

        // Wait until PhotonVision confirms the requested pipeline is active.
        if (camera.getPipelineIndex() != requestedPipelineIndex) {
            latestResult = null;
            return;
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
        if (latestResult == null || !latestResult.hasTargets() || cameraType != Type.APRIL_TAG) {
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

        if (latestResult == null || !latestResult.hasTargets() || cameraType != Type.APRIL_TAG) {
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
        if (latestResult == null || !latestResult.hasTargets() || cameraType != Type.APRIL_TAG) {
            return null; // No valid result or not an AprilTag camera
        }

        for (PhotonTrackedTarget target : latestResult.getTargets()) {
            if (target.getFiducialId() == tagID) {
                Transform3d cameraToTarget = target.getBestCameraToTarget();

                return adjustPose(cameraToTarget);
            }
        }

        return null;
    }

    /**
     * Get a list of all of the specific object poses of the type passed
     * 
     * @param type - The type to look for
     * @return A list of all specific object poses of the type passed
     */
    public List<Pose3d> getObjectsRelativeToBot() {
        ArrayList<Pose3d> poses = new ArrayList<>(); // Initialize the list

        if (latestResult == null || !latestResult.hasTargets() || cameraType != Type.OBJECT) {
            return poses;
        }

        for (PhotonTrackedTarget target : latestResult.getTargets()) { // Iterate through each target and add it
            Pose3d pose = adjustPose(calculateObjectPose(target));

            if (pose == null) { // Skip null poses
                continue;
            }

            poses.add(pose);
        }

        return poses; // Return the list of poses
    }

    /**
     * Calculates the 3D pose of the object relative to the camera using area
     * percent.
     *
     * @param areaPercent - Percent of the total image area the object occupies
     *                    (0-100)
     * @param yawDeg      - Horizontal angle from PhotonVision (degrees)
     * @param pitchDeg    - Vertical angle from PhotonVision (degrees)
     * @param imageWidth  - Camera image width (pixels)
     * @param imageHeight - Camera image height (pixels)
     * @return Transform3d of the object in the camera frame
     */
    public static Transform3d calculateObjectPose(PhotonTrackedTarget target) {
        if (target == null) {
            return null;
        }

        List<TargetCorner> corners = target.getMinAreaRectCorners();

        if (corners.size() != 4) {
            return null;
        }

        double minX = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxY = -Double.MAX_VALUE;

        for (TargetCorner corner : corners) {
            minX = Math.min(minX, corner.x);
            maxX = Math.max(maxX, corner.x);
            minY = Math.min(minY, corner.y);
            maxY = Math.max(maxY, corner.y);
        }

        double pixelWidth = maxX - minX;
        double pixelHeight = maxY - minY;

        if (pixelHeight <= 0) {
            return null;
        }

        // Estimate depth from the apparent height of the cone
        double depth = FY * OBJECT_HEIGHT_M / pixelHeight;

        // Center of the bounding box
        double centerX = (minX + maxX) / 2.0;
        double centerY = (minY + maxY) / 2.0;

        // Convert pixel coordinates to camera coordinates
        double x = depth;
        double y = -(centerX - IMAGE_WIDTH / 2.0) * depth / FX;
        double z = -(centerY - IMAGE_HEIGHT / 2.0) * depth / FY;

        return new Transform3d(
                new Translation3d(x, y, z),
                new Rotation3d());
    }

    private Pose3d adjustPose(Transform3d rawPose) {
        if (rawPose == null) {
            return null;
        }

        Transform3d adjustedPose = robotToCameraTransform.plus(rawPose); // Adjust the pose based on the camera's
                                                                         // position relative to the robot

        return new Pose3d(adjustedPose.getTranslation(), adjustedPose.getRotation());
    }

    public void setPipeline(Pipeline pipeline) {
        if (cameraType == Type.DISABLED) {
            return;
        }

        // Don't allow a camera's processing role to mismatch its pipeline.
        if (cameraType == Type.APRIL_TAG && pipeline != Pipeline.APRIL_TAG) {
            return;
        }

        if (requestedPipelineIndex == pipeline.index) {
            return;
        }

        requestedPipelineIndex = pipeline.index;

        // Discard results from the previous pipeline.
        latestResult = null;

        camera.setPipelineIndex(pipeline.index);

        System.out.println(cameraName + " switching to pipeline " + pipeline.index);
    }

    private static Pipeline getAllianceObjectPipeline() {
        return DriverStationBackend.getAlliance()
                .map(alliance -> alliance == Alliance.RED
                        ? Pipeline.RED_OBJECT
                        : Pipeline.BLUE_OBJECT)
                .orElse(Pipeline.BLUE_OBJECT);
    }

    public boolean connected() {
        return camera.isConnected();
    }
}