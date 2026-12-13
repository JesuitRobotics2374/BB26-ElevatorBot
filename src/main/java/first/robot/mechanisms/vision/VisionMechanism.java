package first.robot.mechanisms.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Rotation3d;

import first.robot.constants.VisionConstants;
import first.robot.mechanisms.vision.Camera.Type;

public class VisionMechanism implements Mechanism {
    private Camera[] cameras;

    private int numCams = VisionConstants.NUMBER_OF_CAMS;
    private Transform3d[] robotToCameraTransforms = VisionConstants.ROBOT_TO_CAMERA_TRANSFORMS;
    private Type[] cameraTypes = VisionConstants.CAMERA_TYPES;

    /** Constructs the vision mechanism and initializes all configured cameras. */
    public VisionMechanism() {
        cameras = new Camera[numCams];

        for (int i = 0; i < numCams; i++) {
            cameras[i] = new Camera(
                    "Camera" + i,
                    robotToCameraTransforms[i],
                    cameraTypes[i]);
        }

        Scheduler.getDefault().addPeriodic(() -> update());
    }

    /** Updates the latest pipeline results for every connected camera. */
    private void update() {
        if (numConnected() == 0) {
            return;
        }

        for (Camera camera : cameras) {
            camera.updateResults();
        }
    }

    /** Returns the number of cameras currently connected. */
    public int numConnected() {
        int count = 0;

        for (Camera camera : cameras) {
            if (camera.connected()) {
                count++;
            }
        }

        return count;
    }

    // ==============================
    // APRILTAG FUNCTIONS
    // ==============================

    /** Returns the latest valid global field-pose estimates from all cameras. */
    public List<PoseEstimateValue> getGlobalFieldPoses() {
        List<PoseEstimateValue> poses = new ArrayList<>();

        for (Camera camera : cameras) {
            PoseEstimateValue estimate = camera.getGlobalFieldPose();

            if (estimate != null) {
                poses.add(estimate);
            }
        }

        return poses;
    }

    /** Returns all unique AprilTag IDs currently visible by connected cameras. */
    public List<Integer> getVisibleTagIDs() {
        List<Integer> visibleTagIDs = new ArrayList<>();

        for (Camera camera : cameras) {
            List<Integer> cameraVisibleTags = camera.getVisibleTagIDs();

            for (Integer tagID : cameraVisibleTags) {
                if (!visibleTagIDs.contains(tagID)) {
                    visibleTagIDs.add(tagID);
                }
            }
        }

        return visibleTagIDs;
    }

    /**
     * Checks whether a specific AprilTag is currently visible.
     *
     * @param tagID fiducial ID to check
     * @return true if the tag is visible
     */
    public boolean canSeeTag(int tagID) {
        return getVisibleTagIDs().contains(tagID);
    }

    /**
     * Returns the average robot-relative pose of a specific AprilTag.
     *
     * @param tagID fiducial ID to locate
     * @return average tag pose, or null if the tag is not visible
     */
    public Pose3d getTagRelativeToBot(int tagID) {
        ArrayList<Pose3d> tagPoses = new ArrayList<>();

        for (Camera camera : cameras) {
            Pose3d tagPose = camera.getTagRelativeToBot(tagID);

            if (tagPose != null) {
                tagPoses.add(tagPose);
            }
        }

        return averagePoses(tagPoses);
    }

    /**
     * Gets the distance from the robot to a specific AprilTag.
     *
     * @param tagID fiducial ID to locate
     * @return tag distance in meters, or -1 if the tag is not visible
     */
    public double getDistanceToTag(int tagID) {
        Pose3d tagPose = getTagRelativeToBot(tagID);

        if (tagPose == null) {
            return -1;
        }

        return tagPose.getTranslation().getNorm();
    }

    /** Returns the visible AprilTag pose nearest to the robot. */
    public Pose3d getNearestTag() {
        List<Integer> visibleTagIDs = getVisibleTagIDs();

        if (visibleTagIDs.isEmpty()) {
            return null;
        }

        Pose3d nearestTagPose = null;
        double nearestDistance = Double.MAX_VALUE;

        for (int tagID : visibleTagIDs) {
            Pose3d tagPose = getTagRelativeToBot(tagID);

            if (tagPose != null) {
                double distance = tagPose.getTranslation().getNorm();

                if (distance < nearestDistance) {
                    nearestDistance = distance;
                    nearestTagPose = tagPose;
                }
            }
        }

        return nearestTagPose;
    }

    // ==============================
    // OBJECT DETECTION FUNCTIONS
    // ==============================

    /**
     * Gets all detected objects relative to the robot.
     *
     * @return list of object poses relative to the robot
     */
    public List<Pose3d> getObjectsRelativeToBot() {
        List<Pose3d> objectPoses = new ArrayList<>();

        for (Camera camera : cameras) {
            objectPoses.addAll(camera.getObjectsRelativeToBot());
        }

        return objectPoses;
    }

    /**
     * Gets the nearest detected object relative to the robot.
     *
     * @return nearest object pose, or null if none are visible
     */
    public Pose3d getNearestObjectRelativeToBot() {
        List<Pose3d> objectPoses = getObjectsRelativeToBot();

        Pose3d nearestObject = null;
        double nearestDistance = Double.MAX_VALUE;

        for (Pose3d objectPose : objectPoses) {
            double distance = objectPose.getTranslation().getNorm();

            if (distance < nearestDistance) {
                nearestDistance = distance;
                nearestObject = objectPose;
            }
        }

        return nearestObject;
    }

    /**
     * Gets all detected objects in field coordinates.
     *
     * @param robotPose current robot pose in field coordinates
     * @return list of global object poses
     */
    public List<Pose2d> getObjectsGlobalPoses(Pose2d robotPose) {
        List<Pose2d> globalPoses = new ArrayList<>();

        if (robotPose == null) {
            return globalPoses;
        }

        for (Pose3d objectPose : getObjectsRelativeToBot()) {
            globalPoses.add(toGlobalPose(objectPose, robotPose).toPose2d());
        }

        return globalPoses;
    }

    /**
     * Gets the nearest detected object in field coordinates.
     *
     * @param robotPose current robot pose in field coordinates
     * @return nearest object pose in field coordinates, or null
     */
    public Pose2d getNearestObjectGlobalPose(Pose2d robotPose) {
        if (robotPose == null) {
            return null;
        }

        Pose3d objectPose = getNearestObjectRelativeToBot();

        if (objectPose == null) {
            return null;
        }

        return toGlobalPose(objectPose, robotPose).toPose2d();
    }

    /**
     * Converts an object pose from robot coordinates to field coordinates.
     *
     * @param objectPose pose relative to the robot
     * @param robotPose current robot pose in field coordinates
     * @return pose in field coordinates
     */
    private Pose3d toGlobalPose(Pose3d objectPose, Pose2d robotPose) {
        Transform3d robotToObject = new Transform3d(
                objectPose.getTranslation(),
                objectPose.getRotation());

        return new Pose3d(robotPose).transformBy(robotToObject);
    }

    /**
     * Creates a command that selects a pipeline for a specific camera.
     *
     * @param cameraIndex index of the camera to configure
     * @param pipeline supplier for the pipeline to select
     * @return command that sets the camera pipeline
     */
    public Command setCameraPipeline(int cameraIndex, Supplier<Camera.Pipeline> pipeline) {
        return run(coroutine -> {
            if (cameraIndex < 0 || cameraIndex >= cameras.length) {
                System.out.println("Invalid camera index: " + cameraIndex);
            } else {
                cameras[cameraIndex].setPipeline(pipeline.get());
            }}).named("Set Camera " + cameraIndex + " Pipeline to " + pipeline);
    }

    // ==============================
    // SHARED FUNCTIONS
    // ==============================

    /**
     * Computes the component-wise average of a list of 3D poses.
     *
     * @param poses poses to average
     * @return average pose, or null if the list is empty
     */
    private Pose3d averagePoses(List<Pose3d> poses) {
        if (poses.isEmpty()) {
            return null;
        }

        double avgX = 0;
        double avgY = 0;
        double avgZ = 0;
        double avgRotX = 0;
        double avgRotY = 0;
        double avgRotZ = 0;

        for (Pose3d pose : poses) {
            avgX += pose.getTranslation().getX();
            avgY += pose.getTranslation().getY();
            avgZ += pose.getTranslation().getZ();

            avgRotX += pose.getRotation().getX();
            avgRotY += pose.getRotation().getY();
            avgRotZ += pose.getRotation().getZ();
        }

        int count = poses.size();

        return new Pose3d(
                avgX / count,
                avgY / count,
                avgZ / count,
                new Rotation3d(
                        avgRotX / count,
                        avgRotY / count,
                        avgRotZ / count));
    }
}