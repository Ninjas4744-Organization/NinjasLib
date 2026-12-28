// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.lib.NinjasLib.localization;


import java.util.NavigableMap;
import java.util.Optional;
import java.util.TreeMap;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.Kinematics;
import org.wpilib.math.kinematics.Odometry;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathSharedStore;
import org.wpilib.math.util.Nat;

/**
 * A generic, odometry-plus-vision pose tracker for a drivetrain of type {@code T} (the wheel/module
 * position type, e.g. {@code SwerveModulePosition[]}). This is the base localization engine used by
 * {@link NinjasSwervePoseTracker}: it fuses wheel/gyro odometry (via a WPILib {@link Odometry}) with
 * asynchronous, latency-compensated vision measurements to produce a single best-estimate {@link
 * Pose2d} of the robot.
 *
 * <p>Odometry-only poses are buffered over a rolling time window, and each accepted vision
 * measurement is stored as a correction relative to that buffer. This lets vision measurements that
 * arrive late (and out of order) still be blended in at the correct point in time, without discarding
 * or reordering odometry updates. {@link #update}/{@link #updateWithTime} must be called every loop for
 * this scheme to work; {@link #addVisionMeasurement} can be called as infrequently as needed.
 */
public class NinjasPoseTracker<T> {
    private final Odometry<T> m_odometry;
    private final Matrix<N3, N3> m_visionK = new Matrix<>(Nat.N3(), Nat.N3());

    private static final double kBufferDuration = 1.5;
    // Maps timestamps to odometry-only pose estimates
    private final TimeInterpolatableBuffer<Pose2d> m_odometryPoseBuffer =
        TimeInterpolatableBuffer.createBuffer(kBufferDuration);
    // Maps timestamps to vision updates
    // Always contains one entry before the oldest entry in m_odometryPoseBuffer, unless there have
    // been no vision measurements after the last reset
    private final NavigableMap<Double, VisionUpdate> m_visionUpdates = new TreeMap<>();

    private Pose2d m_poseEstimate;

    /**
     * Constructs a pose tracker wrapping the given odometry object. Initializes the pose estimate to
     * the odometry object's current pose, and sets a default vision measurement trust (see {@link
     * #setVisionMeasurementStrength}).
     *
     * @param kinematics A correctly-configured kinematics object for your drivetrain. Currently unused
     *     directly by this class, but kept for API symmetry with {@code odometry}.
     * @param odometry A correctly-configured, already-initialized odometry object for your drivetrain.
     */
    @SuppressWarnings("PMD.UnusedFormalParameter")
    public NinjasPoseTracker(
        Kinematics<T, ?, ?> kinematics,
        Odometry<T> odometry) {
        m_odometry = odometry;

        m_poseEstimate = m_odometry.getPose();

        setVisionMeasurementStrength(VecBuilder.fill(0.1, 0.1, 0.05));
    }

    /**
     * Sets how strongly future vision measurements correct the pose estimate, as a diagonal Kalman
     * gain (one value per x/y/theta axis). Larger values trust vision more and pull the pose towards
     * it faster; smaller values trust odometry more. This gain stays in effect until changed again, or
     * overridden per-call by {@link #addVisionMeasurement(Pose2d, double, Matrix)}.
     *
     * @param strength Per-axis trust in [0, 1]: x (meters), y (meters), theta (radians).
     */
    public final void setVisionMeasurementStrength(Matrix<N3, N1> strength) {
        for (int row = 0; row < 3; ++row) {
            m_visionK.set(row, row, strength.get(row, 0));
        }
    }

    /**
     * Resets the robot's position on the field.
     *
     * <p>The gyroscope angle does not need to be reset here on the user's robot code. The library
     * automatically takes care of offsetting the gyro angle.
     *
     * @param gyroAngle The angle reported by the gyroscope.
     * @param wheelPositions The current encoder readings.
     * @param poseMeters The position on the field that your robot is at.
     */
    public void resetPosition(Rotation2d gyroAngle, T wheelPositions, Pose2d poseMeters) {
        // Reset state estimate and error covariance
        m_odometry.resetPosition(gyroAngle, wheelPositions, poseMeters);
        m_odometryPoseBuffer.clear();
        m_visionUpdates.clear();
        m_poseEstimate = m_odometry.getPose();
    }

    /**
     * Resets the robot's pose.
     *
     * @param pose The pose to reset to.
     */
    public void resetPose(Pose2d pose) {
        m_odometry.resetPose(pose);
        m_odometryPoseBuffer.clear();
        m_visionUpdates.clear();
        m_poseEstimate = m_odometry.getPose();
    }

    /**
     * Resets the robot's translation, keeping the current rotation.
     *
     * @param translation The translation to reset to.
     */
    public void resetTranslation(Translation2d translation) {
        m_odometry.resetTranslation(translation);
        m_odometryPoseBuffer.clear();
        m_visionUpdates.clear();
        m_poseEstimate = m_odometry.getPose();
    }

    /**
     * Resets the robot's rotation.
     *
     * @param rotation The rotation to reset to.
     */
    public void resetRotation(Rotation2d rotation) {
        m_odometry.resetRotation(rotation);
        m_odometryPoseBuffer.clear();
        m_visionUpdates.clear();
        m_poseEstimate = m_odometry.getPose();
    }

    /**
     * Gets the estimated robot pose.
     *
     * @return The estimated robot pose in meters.
     */
    public Pose2d getEstimatedPosition() {
        return m_poseEstimate;
    }

    /**
     * Returns the vision-compensated pose at a given timestamp, by sampling the odometry buffer and
     * applying whichever vision correction was active at that time. The timestamp is clamped into the
     * buffer's time range, so this always returns a value once at least one odometry sample exists.
     *
     * @param timestampSeconds The pose's timestamp in seconds.
     * @return The pose at the given timestamp, or {@code Optional.empty()} if no odometry samples have
     *     been recorded yet.
     */
    public Optional<Pose2d> sampleAt(double timestampSeconds) {
        // Step 0: If there are no odometry updates to sample, skip.
        if (m_odometryPoseBuffer.getInternalBuffer().isEmpty()) {
            return Optional.empty();
        }

        // Step 1: Make sure timestamp matches the sample from the odometry pose buffer. (When sampling,
        // the buffer will always use a timestamp between the first and last timestamps)
        double oldestOdometryTimestamp = m_odometryPoseBuffer.getInternalBuffer().firstKey();
        double newestOdometryTimestamp = m_odometryPoseBuffer.getInternalBuffer().lastKey();
        timestampSeconds =
            Math.clamp(timestampSeconds, oldestOdometryTimestamp, newestOdometryTimestamp);

        // Step 2: If there are no applicable vision updates, use the odometry-only information.
        if (m_visionUpdates.isEmpty() || timestampSeconds < m_visionUpdates.firstKey()) {
            return m_odometryPoseBuffer.getSample(timestampSeconds);
        }

        // Step 3: Get the latest vision update from before or at the timestamp to sample at.
        double floorTimestamp = m_visionUpdates.floorKey(timestampSeconds);
        var visionUpdate = m_visionUpdates.get(floorTimestamp);

        // Step 4: Get the pose measured by odometry at the time of the sample.
        var odometryEstimate = m_odometryPoseBuffer.getSample(timestampSeconds);

        // Step 5: Apply the vision compensation to the odometry pose.
        return odometryEstimate.map(odometryPose -> visionUpdate.compensate(odometryPose));
    }

    /** Removes stale vision updates that won't affect sampling. */
    private void cleanUpVisionUpdates() {
        // Step 0: If there are no odometry samples, skip.
        if (m_odometryPoseBuffer.getInternalBuffer().isEmpty()) {
            return;
        }

        // Step 1: Find the oldest timestamp that needs a vision update.
        double oldestOdometryTimestamp = m_odometryPoseBuffer.getInternalBuffer().firstKey();

        // Step 2: If there are no vision updates before that timestamp, skip.
        if (m_visionUpdates.isEmpty() || oldestOdometryTimestamp < m_visionUpdates.firstKey()) {
            return;
        }

        // Step 3: Find the newest vision update timestamp before or at the oldest timestamp.
        double newestNeededVisionUpdateTimestamp = m_visionUpdates.floorKey(oldestOdometryTimestamp);

        // Step 4: Remove all entries strictly before the newest timestamp we need.
        m_visionUpdates.headMap(newestNeededVisionUpdateTimestamp, false).clear();
    }

    /**
     * Adds a vision measurement to the Kalman Filter. This will correct the odometry pose estimate
     * while still accounting for measurement noise.
     *
     * <p>This method can be called as infrequently as you want, as long as you are calling {@link
     * NinjasPoseTracker#update} every loop.
     *
     * <p>To promote stability of the pose estimate and make it robust to bad vision data, we
     * recommend only adding vision measurements that are already within one meter or so of the
     * current pose estimate.
     *
     * @param visionRobotPoseMeters The pose of the robot as measured by the vision camera.
     * @param timestampSeconds The timestamp of the vision measurement in seconds. Note that if you
     *     don't use your own time source by calling {@link
     *     NinjasPoseTracker#updateWithTime(double,Rotation2d,Object)} then you must use a timestamp with
     *     an epoch since FPGA startup (i.e., the epoch of this timestamp is the same epoch as {@link
     *     org.wpilib.system.Timer#getTimestamp()}.) This means that you should use {@link
     *     org.wpilib.system.Timer#getTimestamp()} as your time source or sync the epochs.
     */
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        // Step 0: If this measurement is old enough to be outside the pose buffer's timespan, skip.
        if (m_odometryPoseBuffer.getInternalBuffer().isEmpty()
            || m_odometryPoseBuffer.getInternalBuffer().lastKey() - kBufferDuration
            > timestampSeconds) {
            return;
        }

        // Step 1: Clean up any old entries
        cleanUpVisionUpdates();

        // Step 2: Get the pose measured by odometry at the moment the vision measurement was made.
        var odometrySample = m_odometryPoseBuffer.getSample(timestampSeconds);

        if (odometrySample.isEmpty()) {
            return;
        }

        // Step 3: Get the vision-compensated pose estimate at the moment the vision measurement was
        // made.
        var visionSample = sampleAt(timestampSeconds);

        if (visionSample.isEmpty()) {
            return;
        }

        // Step 4: Measure the twist between the old pose estimate and the vision pose.
        var twist = visionRobotPoseMeters.minus(visionSample.get()).log();

        // Step 5: We should not trust the twist entirely, so instead we scale this twist by a Kalman
        // gain matrix representing how much we trust vision measurements compared to our current pose.
        var k_times_twist = m_visionK.times(VecBuilder.fill(twist.dx, twist.dy, twist.dtheta));

        // Step 6: Convert back to Twist2d.
        var scaledTwist =
            new Twist2d(k_times_twist.get(0, 0), k_times_twist.get(1, 0), k_times_twist.get(2, 0));

        // Step 7: Calculate and record the vision update.
        var visionUpdate = new VisionUpdate(visionSample.get().plus(scaledTwist.exp()), odometrySample.get());
        m_visionUpdates.put(timestampSeconds, visionUpdate);

        // Step 8: Remove later vision measurements. (Matches previous behavior)
        m_visionUpdates.tailMap(timestampSeconds, false).entrySet().clear();

        // Step 9: Update latest pose estimate. Since we cleared all updates after this vision update,
        // it's guaranteed to be the latest vision update.
        m_poseEstimate = visionUpdate.compensate(m_odometry.getPose());
    }

    /**
     * Adds a vision measurement to the Kalman Filter. This will correct the odometry pose estimate
     * while still accounting for measurement noise.
     *
     * <p>This method can be called as infrequently as you want, as long as you are calling {@link
     * NinjasPoseTracker#update} every loop.
     *
     * <p>To promote stability of the pose estimate and make it robust to bad vision data, we
     * recommend only adding vision measurements that are already within one meter or so of the
     * current pose estimate.
     *
     * <p>Note that the vision measurement standard deviations passed into this method will continue
     * to apply to future measurements until a subsequent call to {@link
     * NinjasPoseTracker#setVisionMeasurementStrength(Matrix)} or this method.
     *
     * @param visionRobotPoseMeters The pose of the robot as measured by the vision camera.
     * @param timestampSeconds The timestamp of the vision measurement in seconds. Note that if you
     *     don't use your own time source by calling {@link #updateWithTime}, then you must use a
     *     timestamp with an epoch since FPGA startup (i.e., the epoch of this timestamp is the same
     *     epoch as {@link org.wpilib.system.Timer#getTimestamp()}). This means that you
     *     should use {@link org.wpilib.system.Timer#getTimestamp()} as your time source in
     *     this case.
     * @param visionMeasurementStdDevs Standard deviations of the vision pose measurement (x position
     *     in meters, y position in meters, and heading in radians). Increase these numbers to trust
     *     the vision pose measurement less.
     */
    public void addVisionMeasurement(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs) {
        setVisionMeasurementStrength(visionMeasurementStdDevs);
        addVisionMeasurement(visionRobotPoseMeters, timestampSeconds);
    }

    /**
     * Updates the pose estimator with wheel encoder and gyro information. This should be called every
     * loop.
     *
     * @param gyroAngle The current gyro angle.
     * @param wheelPositions The current encoder readings.
     * @return The estimated pose of the robot in meters.
     */
    public Pose2d update(Rotation2d gyroAngle, T wheelPositions) {
        return updateWithTime(MathSharedStore.getTimestamp(), gyroAngle, wheelPositions);
    }

    /**
     * Updates the pose estimator with wheel encoder and gyro information. This should be called every
     * loop.
     *
     * @param currentTimeSeconds Time at which this method was called, in seconds.
     * @param gyroAngle The current gyro angle.
     * @param wheelPositions The current encoder readings.
     * @return The estimated pose of the robot in meters.
     */
    public Pose2d updateWithTime(double currentTimeSeconds, Rotation2d gyroAngle, T wheelPositions) {
        var odometryEstimate = m_odometry.update(gyroAngle, wheelPositions);

        m_odometryPoseBuffer.addSample(currentTimeSeconds, odometryEstimate);

        if (m_visionUpdates.isEmpty()) {
            m_poseEstimate = odometryEstimate;
        } else {
            var visionUpdate = m_visionUpdates.get(m_visionUpdates.lastKey());
            m_poseEstimate = visionUpdate.compensate(odometryEstimate);
        }

        return getEstimatedPosition();
    }

    /**
     * Represents a vision update record. The record contains the vision-compensated pose estimate as
     * well as the corresponding odometry pose estimate.
     */
    private static final class VisionUpdate {
        // The vision-compensated pose estimate.
        private final Pose2d visionPose;

        // The pose estimated based solely on odometry.
        private final Pose2d odometryPose;

        /**
         * Constructs a vision update record with the specified parameters.
         *
         * @param visionPose The vision-compensated pose estimate.
         * @param odometryPose The pose estimate based solely on odometry.
         */
        private VisionUpdate(Pose2d visionPose, Pose2d odometryPose) {
            this.visionPose = visionPose;
            this.odometryPose = odometryPose;
        }

        /**
         * Returns the vision-compensated version of the pose. Specifically, changes the pose from being
         * relative to this record's odometry pose to being relative to this record's vision pose.
         *
         * @param pose The pose to compensate.
         * @return The compensated pose.
         */
        public Pose2d compensate(Pose2d pose) {
            var delta = pose.minus(this.odometryPose);
            return this.visionPose.plus(delta);
        }
    }
}
