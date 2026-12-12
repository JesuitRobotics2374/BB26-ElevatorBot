package first.robot.constants;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

import first.robot.mechanisms.vision.Camera.Type;

public class VisionConstants {
    public static final String FIELD_LAYOUT = "src/main/deploy/Bunnybots-2026.json";
    
    public static final int NUMBER_OF_CAMS = 2;

    public static final Transform3d[] ROBOT_TO_CAMERA_TRANSFORMS = {
        new Transform3d(0.27305, 0.019, 0.07, new Rotation3d(0, Math.toRadians(-22), 0)),
        new Transform3d(0.13335, -0.23495, 0.13335, new Rotation3d(0, 0, Math.toRadians(17)))
    };

    public static final Type[] CAMERA_TYPES = {
        Type.APRIL_TAG,
        Type.APRIL_TAG
    };
}
