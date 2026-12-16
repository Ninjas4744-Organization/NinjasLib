package first.lib.NinjasLib.localization.vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.DoubleArrayEntry;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedDoubleArray;

import java.util.Arrays;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * The subset of Limelight's {@code LimelightHelpers} (v1.12, for LLOS 2025.0 or later) that NinjasLib
 * uses, ported to WPILib 2027: MegaTag1/MegaTag2 pose estimates, robot orientation for MegaTag2, IMU
 * mode, and the fiducial ID filter. It talks to the Limelight over the same NetworkTables keys as the
 * upstream library.
 * <p>
 * The upstream file also parses the Limelight's JSON results with Jackson, which WPILib 2027 no longer
 * ships, so that part is not included. Replace this file with Limelight's official 2027
 * LimelightHelpers once one is published.
 */
public final class LimelightHelpers {
    private LimelightHelpers() {}

    private static final Map<String, DoubleArrayEntry> doubleArrayEntries = new ConcurrentHashMap<>();

    /** Number of values the Limelight sends per fiducial after the 11 pose-estimate header values. */
    private static final int VALUES_PER_FIDUCIAL = 7;
    private static final int POSE_HEADER_LENGTH = 11;

    /** A single AprilTag detection, as reported alongside a pose estimate. */
    public static class RawFiducial {
        /** The AprilTag ID. */
        public int id = 0;
        /** Horizontal offset from the crosshair, normalized. */
        public double txnc = 0;
        /** Vertical offset from the crosshair, normalized. */
        public double tync = 0;
        /** Target area, 0-100 percent of the image. */
        public double ta = 0;
        /** Distance from the camera to the tag, meters. */
        public double distToCamera = 0;
        /** Distance from the robot to the tag, meters. */
        public double distToRobot = 0;
        /** Pose ambiguity of this tag, 0-1. */
        public double ambiguity = 0;

        /** Creates a detection with every field set. */
        public RawFiducial(int id, double txnc, double tync, double ta, double distToCamera, double distToRobot, double ambiguity) {
            this.id = id;
            this.txnc = txnc;
            this.tync = tync;
            this.ta = ta;
            this.distToCamera = distToCamera;
            this.distToRobot = distToRobot;
            this.ambiguity = ambiguity;
        }
    }

    /** A robot pose estimate from the Limelight, with the detections that produced it. */
    public static class PoseEstimate {
        /** The estimated robot pose. */
        public Pose2d pose;
        /** When the image was captured, in seconds on the robot's clock (latency already subtracted). */
        public double timestampSeconds;
        /** Total pipeline and publish latency, milliseconds. */
        public double latency;
        /** How many tags were used. */
        public int tagCount;
        /** The distance between the farthest-apart tags used, meters. */
        public double tagSpan;
        /** Average distance to the tags used, meters. */
        public double avgTagDist;
        /** Average area of the tags used, percent of the image. */
        public double avgTagArea;
        /** The tags used. Empty if the Limelight's per-tag data didn't match {@link #tagCount}. */
        public RawFiducial[] rawFiducials;
        /** Whether this is a MegaTag2 estimate. */
        public boolean isMegaTag2;

        /** Creates an estimate with every field set. */
        public PoseEstimate(Pose2d pose, double timestampSeconds, double latency, int tagCount, double tagSpan,
                            double avgTagDist, double avgTagArea, RawFiducial[] rawFiducials, boolean isMegaTag2) {
            this.pose = pose;
            this.timestampSeconds = timestampSeconds;
            this.latency = latency;
            this.tagCount = tagCount;
            this.tagSpan = tagSpan;
            this.avgTagDist = avgTagDist;
            this.avgTagArea = avgTagArea;
            this.rawFiducials = rawFiducials;
            this.isMegaTag2 = isMegaTag2;
        }
    }

    private static String sanitizeName(String name) {
        return (name == null || name.isEmpty()) ? "limelight" : name;
    }

    /** @return the Limelight's NetworkTables table */
    public static NetworkTable getLimelightNTTable(String limelightName) {
        return NetworkTableInstance.getDefault().getTable(sanitizeName(limelightName));
    }

    private static DoubleArrayEntry getLimelightDoubleArrayEntry(String limelightName, String entryName) {
        String table = sanitizeName(limelightName);
        return doubleArrayEntries.computeIfAbsent(table + "/" + entryName,
            k -> getLimelightNTTable(table).getDoubleArrayTopic(entryName).getEntry(new double[0]));
    }

    private static void setLimelightNTDouble(String limelightName, String entryName, double value) {
        getLimelightNTTable(limelightName).getEntry(entryName).setDouble(value);
    }

    private static void setLimelightNTDoubleArray(String limelightName, String entryName, double[] values) {
        getLimelightNTTable(limelightName).getEntry(entryName).setDoubleArray(values);
    }

    private static double extractArrayEntry(double[] array, int position) {
        return array.length < position + 1 ? 0 : array[position];
    }

    private static Pose2d toPose2D(double[] array) {
        if (array.length < 6)
            return new Pose2d();
        return new Pose2d(new Translation2d(array[0], array[1]), Rotation2d.fromDegrees(array[5]));
    }

    private static PoseEstimate getBotPoseEstimate(String limelightName, String entryName, boolean isMegaTag2) {
        TimestampedDoubleArray tsValue = getLimelightDoubleArrayEntry(limelightName, entryName).getAtomic();
        double[] poseArray = tsValue.value;
        if (poseArray.length == 0)
            return null;

        Pose2d pose = toPose2D(poseArray);
        double latency = extractArrayEntry(poseArray, 6);
        int tagCount = (int) extractArrayEntry(poseArray, 7);
        double tagSpan = extractArrayEntry(poseArray, 8);
        double tagDist = extractArrayEntry(poseArray, 9);
        double tagArea = extractArrayEntry(poseArray, 10);

        // NT timestamps are microseconds on the robot's clock; subtract the Limelight's latency
        double adjustedTimestamp = (tsValue.timestamp / 1e6) - (latency / 1000.0);

        RawFiducial[] rawFiducials = new RawFiducial[0];
        if (poseArray.length == POSE_HEADER_LENGTH + VALUES_PER_FIDUCIAL * tagCount) {
            rawFiducials = new RawFiducial[tagCount];
            for (int i = 0; i < tagCount; i++) {
                int base = POSE_HEADER_LENGTH + i * VALUES_PER_FIDUCIAL;
                rawFiducials[i] = new RawFiducial((int) poseArray[base], poseArray[base + 1], poseArray[base + 2],
                    poseArray[base + 3], poseArray[base + 4], poseArray[base + 5], poseArray[base + 6]);
            }
        }

        return new PoseEstimate(pose, adjustedTimestamp, latency, tagCount, tagSpan, tagDist, tagArea, rawFiducials, isMegaTag2);
    }

    /** @return the MegaTag1 robot pose estimate in the blue-origin WPILib field frame, or {@code null} if none was published */
    public static PoseEstimate getBotPoseEstimate_wpiBlue(String limelightName) {
        return getBotPoseEstimate(limelightName, "botpose_wpiblue", false);
    }

    /** @return the MegaTag1 robot pose estimate in the red-origin WPILib field frame, or {@code null} if none was published */
    public static PoseEstimate getBotPoseEstimate_wpiRed(String limelightName) {
        return getBotPoseEstimate(limelightName, "botpose_wpired", false);
    }

    /**
     * @return the MegaTag2 robot pose estimate in the blue-origin WPILib field frame, or {@code null}
     *         if none was published. Requires {@link #SetRobotOrientation} to be called every loop.
     */
    public static PoseEstimate getBotPoseEstimate_wpiBlue_MegaTag2(String limelightName) {
        return getBotPoseEstimate(limelightName, "botpose_orb_wpiblue", true);
    }

    /**
     * @return the MegaTag2 robot pose estimate in the red-origin WPILib field frame, or {@code null}
     *         if none was published. Requires {@link #SetRobotOrientation} to be called every loop.
     */
    public static PoseEstimate getBotPoseEstimate_wpiRed_MegaTag2(String limelightName) {
        return getBotPoseEstimate(limelightName, "botpose_orb_wpired", true);
    }

    /**
     * Sends the robot's orientation to the Limelight for MegaTag2, and flushes NetworkTables so it
     * arrives this loop. Angles in degrees, rates in degrees per second.
     */
    public static void SetRobotOrientation(String limelightName, double yaw, double yawRate,
                                           double pitch, double pitchRate, double roll, double rollRate) {
        setLimelightNTDoubleArray(limelightName, "robot_orientation_set",
            new double[] {yaw, yawRate, pitch, pitchRate, roll, rollRate});
        NetworkTableInstance.getDefault().flush();
    }

    /**
     * Sets how the Limelight 4's internal IMU is used: 0 = use external orientation only,
     * 1 = use external orientation and seed the internal IMU, 2 = use the internal IMU, and so on
     * (see Limelight's documentation).
     */
    public static void SetIMUMode(String limelightName, int mode) {
        setLimelightNTDouble(limelightName, "imumode_set", mode);
    }

    /** Restricts which AprilTag IDs the Limelight uses for localization. */
    public static void SetFiducialIDFiltersOverride(String limelightName, int[] validIDs) {
        setLimelightNTDoubleArray(limelightName, "fiducial_id_filters_set",
            Arrays.stream(validIDs).asDoubleStream().toArray());
    }
}
