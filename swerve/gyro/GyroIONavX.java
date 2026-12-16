package first.lib.NinjasLib.swerve.gyro;

import com.studica.frc.Navx;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import first.lib.NinjasLib.localization.OdometryThread;
import first.lib.NinjasLib.util.NinjasLogger;

import java.util.Queue;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

/**
 * {@link GyroIO} implementation for a Studica NavX3 IMU, over CAN or USB. Registers a yaw sampling
 * signal with the {@link OdometryThread} for high-frequency odometry.
 * <p>
 * 2027 notes: StudicaLib replaced {@code AHRS} with {@link Navx}, and SystemCore has no MXP/SPI port,
 * so the NavX is now connected over CAN (by CAN ID) or USB. NavX3 yaw is counter-clockwise positive
 * (WPILib convention), unlike the old AHRS's clockwise-positive {@code getYaw()}, so re-check your
 * {@code gyroInverted} setting. All getters return {@link java.util.Optional}; when a reading is
 * missing, the last good value is kept.
 */
public class GyroIONavX implements GyroIO {
    private static final int MAX_NAVX_RATE_HZ = 200;

    private final Navx navX;
    private Queue<Double> yawPositionQueue;
    private Queue<Double> yawTimestampQueue;
    private final boolean inverted;
    private Rotation2d yawOffset = Rotation2d.ZERO;
    /** Software re-seat of the raw yaw, since the NavX3 can only reset its yaw to zero. */
    private double yawAdjustDegrees = 0;
    private volatile double lastRawYawDegrees = 0;
    private GyroIOInputs lastInputs = new GyroIOInputs();

    /**
     * Opens a NavX3 over CAN.
     *
     * @param canId the NavX3's CAN ID
     * @param bus the SystemCore CAN port it is wired to
     * @param frequency the NavX update frequency in Hz (clamped to the NavX3's 1-200 Hz range)
     * @param inverted whether to negate the raw yaw reading
     */
    public GyroIONavX(int canId, CANPort bus, int frequency, boolean inverted) {
        this(new Navx(canId, bus, Math.clamp(frequency, 1, MAX_NAVX_RATE_HZ)), frequency, inverted);
    }

    /**
     * Opens the NavX3 plugged into any SystemCore USB port.
     *
     * @param frequency the NavX update frequency in Hz (clamped to the NavX3's 1-200 Hz range)
     * @param inverted whether to negate the raw yaw reading
     */
    public GyroIONavX(int frequency, boolean inverted) {
        this(Navx.usb(Math.clamp(frequency, 1, MAX_NAVX_RATE_HZ)), frequency, inverted);
    }

    private GyroIONavX(Navx navX, int frequency, boolean inverted) {
        this.navX = navX;
        this.inverted = inverted;
        if (frequency > 50) {
            yawTimestampQueue = OdometryThread.getInstance().makeTimestampQueue();
            yawPositionQueue = OdometryThread.getInstance().registerSignal(this::readRawYawDegrees);
        }
    }

    /** The NavX's own yaw, in degrees, or the last good value if it isn't streaming right now. */
    private double readRawYawDegrees() {
        navX.getYaw().ifPresent(yaw -> lastRawYawDegrees = yaw.in(Degrees));
        return lastRawYawDegrees;
    }

    /** Applies inversion and the software re-seat to a raw NavX yaw. */
    private Rotation2d toYaw(double rawYawDegrees) {
        return Rotation2d.fromDegrees((inverted ? -1 : 1) * rawYawDegrees + yawAdjustDegrees);
    }

    /** {@inheritDoc} */
    @Override
    public GyroIOInputs update() {
        GyroIOInputs inputs = new GyroIOInputs();

        inputs.yaw = toYaw(readRawYawDegrees());
        inputs.yawOffsetted = inputs.yaw.plus(yawOffset);
        inputs.pitch = navX.getPitch().map(p -> Rotation2d.fromDegrees(p.in(Degrees))).orElse(lastInputs.pitch);
        inputs.roll = navX.getRoll().map(r -> Rotation2d.fromDegrees(r.in(Degrees))).orElse(lastInputs.roll);

        var acceleration = navX.getLinearAcceleration();
        inputs.accelerationX = acceleration.map(a -> a.x().in(MetersPerSecondPerSecond)).orElse(lastInputs.accelerationX);
        inputs.accelerationY = acceleration.map(a -> a.y().in(MetersPerSecondPerSecond)).orElse(lastInputs.accelerationY);
        inputs.accelerationZ = acceleration.map(a -> a.z().in(MetersPerSecondPerSecond)).orElse(lastInputs.accelerationZ);

        if (yawTimestampQueue != null) {
            inputs.odometryYawTimestamps =
                    yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
            inputs.odometryYawPositions =
                    yawPositionQueue.stream()
                            .map((Double value) -> toYaw(value).plus(yawOffset))
                            .toArray(Rotation2d[]::new);
            yawTimestampQueue.clear();
            yawPositionQueue.clear();
        }

        lastInputs = inputs;
        return inputs;
    }

    /**
     * {@inheritDoc} Same behavior as {@link GyroIOPigeon2}: the raw yaw is re-seated to {@code yaw}
     * (in software, since the NavX3 can only reset to zero), and the change is folded into
     * {@code yawOffset} so the offsetted yaw stays continuous.
     */
    @Override
    public void resetGyroYaw(Rotation2d yaw) {
        Rotation2d current = toYaw(readRawYawDegrees());
        NinjasLogger.logEvent("[Gyro Reset] " + current.getDegrees() + " -> " + yaw.getDegrees());

        yawOffset = yawOffset.plus(current.minus(yaw));
        yawAdjustDegrees += yaw.minus(current).getDegrees();
    }
}
