package first.robot.constants;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public class VisionConstants {
    public static final String FIELD_LAYOUT = "src/main/deploy/Bunnybots-2026.json";
    
    public static final int NUMBER_OF_CAMS = 1;

    public static final Transform3d[] ROBOT_TO_CAMERA_TRANSFORMS = {
        new Transform3d(0.28, 0.0127, 0.07, new Rotation3d(0, Math.toRadians(-22), 0))
    };
}
