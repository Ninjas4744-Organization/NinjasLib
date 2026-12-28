package first.lib.NinjasLib.swerve.gyro;

import org.wpilib.math.geometry.Rotation2d;
import first.lib.NinjasLib.localization.OdometryThread;
import first.lib.NinjasLib.util.NinjasLogger;

import java.util.Queue;

/**
 * Simulation implementation of {@link GyroIO}. The simulated heading is integrated by
 * {@link first.lib.NinjasLib.swerve.Swerve} from the simulated modules' motion via {@link #addYaw}.
 * Resets behave like {@link GyroIOPigeon2}: the raw yaw is re-seated and the change is folded into
 * the offset, so the offsetted yaw used for odometry stays continuous.
 * <p>
 * 2027 note: this used to wrap maple-sim's {@code GyroSimulation}, which has no WPILib 2027 build yet.
 */
public class GyroIOSim implements GyroIO {
    /** The simulated robot's true heading. */
    private volatile Rotation2d simulatedYaw;
    private final boolean inverted;
    private Rotation2d yawAdjust = Rotation2d.ZERO;
    private Rotation2d yawOffset = Rotation2d.ZERO;
    private Queue<Double> yawPositionQueue;
    private Queue<Double> yawTimestampQueue;

    /**
     * Starts at a heading of zero, like a real gyro at boot; the robot's starting rotation is applied
     * by {@link first.lib.NinjasLib.localization.RobotPose#setRobotPose}.
     *
     * @param frequency the odometry thread frequency in Hz; above 50, yaw is also sampled by the {@link OdometryThread}
     * @param inverted whether to negate the simulated yaw reading
     */
    public GyroIOSim(int frequency, boolean inverted) {
        this.simulatedYaw = Rotation2d.ZERO;
        this.inverted = inverted;

        if (frequency > 50) {
            yawTimestampQueue = OdometryThread.getInstance().makeTimestampQueue();
            yawPositionQueue = OdometryThread.getInstance().registerSignal(() -> simulatedYaw.getDegrees());
        }
    }

    /** Rotates the simulated robot by {@code delta} (counter-clockwise positive). */
    public void addYaw(Rotation2d delta) {
        simulatedYaw = simulatedYaw.plus(delta);
    }

    /** Applies inversion and the reset re-seat to a true simulated heading, in degrees. */
    private Rotation2d toYaw(double simulatedYawDegrees) {
        return Rotation2d.fromDegrees((inverted ? -1 : 1) * simulatedYawDegrees).plus(yawAdjust);
    }

    /** {@inheritDoc} Note that pitch, roll and acceleration are not simulated and stay at their default values. */
    @Override
    public GyroIOInputs update() {
        GyroIOInputs inputs = new GyroIOInputs();

        inputs.yaw = toYaw(simulatedYaw.getDegrees());
        inputs.yawOffsetted = inputs.yaw.plus(yawOffset);

        if (yawTimestampQueue != null) {
            inputs.odometryYawTimestamps =
                    yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
            inputs.odometryYawPositions =
                    yawPositionQueue.stream()
                            .map(x -> toYaw(x).plus(yawOffset))
                            .toArray(Rotation2d[]::new);
            yawTimestampQueue.clear();
            yawPositionQueue.clear();
        }

        return inputs;
    }

    /**
     * {@inheritDoc}
     * <p>
     * The simulated robot itself doesn't turn: the reported yaw is re-seated to {@code yaw}, and the
     * same change is folded into {@code yawOffset}, so the offsetted yaw (used for odometry) doesn't
     * jump.
     */
    @Override
    public void resetGyroYaw(Rotation2d yaw) {
        Rotation2d current = toYaw(simulatedYaw.getDegrees());
        NinjasLogger.logEvent("[Gyro Reset] " + current.getDegrees() + " -> " + yaw.getDegrees());

        yawOffset = yawOffset.plus(current.minus(yaw));
        yawAdjust = yawAdjust.plus(yaw.minus(current));
    }
}
