package first.lib.NinjasLib.localization.vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;

import java.util.Optional;

/**
 * The link between {@link Vision} and the PhotonVision-backed classes ({@code PhotonVisionCameraIO},
 * {@code PhotonVisionSimCameraIO} and {@code PhotonVisionSupportImpl}).
 * <p>
 * 2027 note: PhotonLib has no build for WPILib 2027 alpha 8 yet, so those classes are excluded from
 * the build in {@code build.gradle} and {@link Vision} runs Limelight-only. Once a PhotonLib 2027
 * vendordep is available, add it and delete the exclude block; {@link #load} then finds the
 * implementation and PhotonVision cameras (and simulated vision) work again with no other changes.
 */
public interface PhotonVisionSupport {
    /** Fully qualified name of the PhotonLib-backed implementation, loaded by name so this compiles without PhotonLib. */
    String IMPLEMENTATION = "first.lib.NinjasLib.localization.vision.PhotonVisionSupportImpl";

    /** Creates a real PhotonVision camera. */
    VisionCameraIO createCamera(String name, Transform3d cameraPose, VisionConstants constants);

    /** Creates a simulated PhotonVision camera and adds it to the simulated vision system. */
    VisionCameraIO createSimCamera(String name, Transform3d cameraPose, VisionConstants constants);

    /** Advances the simulated vision system to the robot's current pose. No-op on a real robot. */
    void updateSim(Pose2d robotPose);

    /**
     * @param constants the vision configuration, used to load the field layout for simulation
     * @return the PhotonVision implementation, or empty if PhotonLib isn't part of this build
     */
    static Optional<PhotonVisionSupport> load(VisionConstants constants) {
        Class<?> implementation;
        try {
            implementation = Class.forName(IMPLEMENTATION);
        } catch (ClassNotFoundException e) {
            return Optional.empty();
        }

        try {
            return Optional.of((PhotonVisionSupport) implementation.getConstructor(VisionConstants.class).newInstance(constants));
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("Failed to create " + IMPLEMENTATION, e);
        }
    }
}
