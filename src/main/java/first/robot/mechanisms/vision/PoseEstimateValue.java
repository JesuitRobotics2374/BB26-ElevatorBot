package first.robot.mechanisms.vision;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.*;

public class PoseEstimateValue {
    public final Pose3d estimatedPose;
    public final double timestampSeconds;
    public final Matrix<N3, N1> standardDeviations;

    public PoseEstimateValue(Pose3d estimatedPose, double timestampSeconds, Matrix<N3, N1> standardDeviations) {
        this.estimatedPose = estimatedPose;
        this.timestampSeconds = timestampSeconds;
        this.standardDeviations = standardDeviations;
    }
}