package first.lib.NinjasLib.localization.vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;
import first.robot.Robot;
import org.photonvision.simulation.VisionSystemSim;

import java.util.List;

/**
 * PhotonLib-backed {@link PhotonVisionSupport}, loaded by {@link Vision} through
 * {@link PhotonVisionSupport#load}. Owns the shared {@code VisionSystemSim} in simulation.
 * <p>
 * 2027 note: excluded from the build until PhotonLib has a WPILib 2027 alpha 8 build; see
 * {@link PhotonVisionSupport}.
 */
public class PhotonVisionSupportImpl implements PhotonVisionSupport {
    private VisionSystemSim sim;

    /** @param constants the vision configuration, used to load the field's AprilTags into the simulation */
    public PhotonVisionSupportImpl(VisionConstants constants) {
        if (Robot.isSimulation()) {
            sim = new VisionSystemSim("main");
            sim.addAprilTags(constants.fieldLayoutGetter.getFieldLayout(List.of()).get());
        }
    }

    @Override
    public VisionCameraIO createCamera(String name, Transform3d cameraPose, VisionConstants constants) {
        return new PhotonVisionCameraIO(name, cameraPose, constants);
    }

    @Override
    public VisionCameraIO createSimCamera(String name, Transform3d cameraPose, VisionConstants constants) {
        PhotonVisionSimCameraIO camera = new PhotonVisionSimCameraIO(name, cameraPose, constants);
        sim.addCamera(camera.getSim(), cameraPose);
        return camera;
    }

    @Override
    public void updateSim(Pose2d robotPose) {
        if (sim != null)
            sim.update(robotPose);
    }
}
