package first.robot.mechanisms.vision;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

import first.robot.constants.VisionConstants;

public class VisionMechanism implements Mechanism{
    private Camera[] cameras;

    private int numCams = VisionConstants.NUMBER_OF_CAMS; // Number of cameras on the robot
    private Transform3d[] robotToCameraTransforms = {
        new Transform3d(0.28, 0.025, 0.07, new Rotation3d(0, Math.toRadians(-22), 0))
    };

    public VisionMechanism() {
        cameras = new Camera[numCams];

        for (int i = 0; i < numCams; i++) {
            cameras[i] = new Camera("Camera" + i, robotToCameraTransforms[i]);
        }

       Scheduler.getDefault().addPeriodic(() -> update()); // Update every 20ms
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

        for (int i = 0; i < numCams; i++) {
            if (cameras[i].connected()) {
                count++;
            }
        }

        return count;
    }

    public List<PoseEstimateValue> getGlobalFieldPoses() {
        List<PoseEstimateValue> poses = new ArrayList<>();

        if (numConnected() == 0) {
            return poses;
        }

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

        if (numConnected() == 0) {
            return visibleTagIDs;
        }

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
        List<Integer> visibleTagIDs = getVisibleTagIDs();

        return visibleTagIDs.contains(tagID);
    }

    public Pose3d getTagRelativeToBot(int tagID) {
        ArrayList<Pose3d> tagPoses = new ArrayList<>();

        if (numConnected() == 0) {
            return averagePoses(tagPoses);
        }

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
            return -1; // Tag not visible
        }

        return tagPose.getTranslation().getNorm(); // Return the distance to the tag
    }

    public Pose3d getNearestTag() {
        List<Integer> visibleTagIDs = getVisibleTagIDs();

        if (visibleTagIDs.isEmpty()) {
            return null; // No tags visible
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

    private Pose3d averagePoses(List<Pose3d> poses) {
        if (poses.isEmpty()) {
            return null; // No poses to average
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
        return new Pose3d(avgX / count, avgY / count, avgZ / count, new Rotation3d(avgRotX / count, avgRotY / count, avgRotZ / count));
    }
}