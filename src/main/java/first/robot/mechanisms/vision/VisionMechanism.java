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

    private void update() {
        if (numConnected() == 0) {
            return;
        }

        for (Camera camera : cameras) {
            camera.updateResults();
        }
    }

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

    public boolean canSeeTag(int tagID) {
        return getVisibleTagIDs().contains(tagID);
    }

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

    public double getDistanceToTag(int tagID) {
        Pose3d tagPose = getTagRelativeToBot(tagID);

        if (tagPose == null) {
            return -1;
        }

        return tagPose.getTranslation().getNorm();
    }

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
     * @return List of object poses relative to the robot.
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
     * @return Nearest object pose, or null if none are visible.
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
     * @param robotPose Current robot pose in field coordinates.
     * @return List of global object poses.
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
     * @param robotPose Current robot pose in field coordinates.
     * @return Nearest object pose in field coordinates, or null.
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
     */
    private Pose3d toGlobalPose(Pose3d objectPose, Pose2d robotPose) {
        Transform3d robotToObject = new Transform3d(
                objectPose.getTranslation(),
                objectPose.getRotation());

        return new Pose3d(robotPose).transformBy(robotToObject);
    }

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