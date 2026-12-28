package first.lib.NinjasLib.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** {@link SwerveSpeeds}: field/robot-relative conversions, equality and the log struct. */
class SwerveSpeedsTest {
    private static final double TOLERANCE = 1e-9;

    private static void assertSpeeds(double vx, double vy, double omega, boolean fieldRelative, SwerveSpeeds actual) {
        assertEquals(vx, actual.vx, TOLERANCE, "vx of " + actual);
        assertEquals(vy, actual.vy, TOLERANCE, "vy of " + actual);
        assertEquals(omega, actual.omega, TOLERANCE, "omega of " + actual);
        assertEquals(fieldRelative, actual.fieldRelative, "fieldRelative of " + actual);
    }

    @Test
    void defaultIsZeroAndRobotRelative() {
        assertSpeeds(0, 0, 0, false, new SwerveSpeeds());
    }

    @Test
    void constructorsAgree() {
        SwerveSpeeds fromNumbers = new SwerveSpeeds(1, 2, 3, true);
        assertEquals(fromNumbers, new SwerveSpeeds(new Translation2d(1, 2), 3, true));
        assertEquals(fromNumbers, new SwerveSpeeds(new org.wpilib.math.kinematics.ChassisVelocities(1, 2, 3), true));
    }

    @Test
    void speedIsTheLengthOfTheTranslation() {
        SwerveSpeeds speeds = new SwerveSpeeds(3, 4, 7, false);
        assertEquals(5, speeds.getSpeed(), TOLERANCE);
        assertEquals(new Translation2d(3, 4), speeds.toTranslation());
    }

    @Test
    void robotRelativeForwardWhileFacingLeftIsFieldRelativeLeft() {
        SwerveSpeeds robotRelative = new SwerveSpeeds(1, 0, 0.5, false);
        assertSpeeds(0, 1, 0.5, true, robotRelative.getAsFieldRelative(Rotation2d.CCW_90DEG));
    }

    @Test
    void fieldRelativeForwardWhileFacingLeftIsRobotRelativeRight() {
        SwerveSpeeds fieldRelative = new SwerveSpeeds(1, 0, 0.5, true);
        assertSpeeds(0, -1, 0.5, false, fieldRelative.getAsRobotRelative(Rotation2d.CCW_90DEG));
    }

    @Test
    void facingBackwardsFlipsTheDirection() {
        assertSpeeds(-2, -1, 0, false, new SwerveSpeeds(2, 1, 0, true).getAsRobotRelative(Rotation2d.k180deg));
    }

    @Test
    void facingForwardChangesNothingButTheFlag() {
        assertSpeeds(2, 1, 3, false, new SwerveSpeeds(2, 1, 3, true).getAsRobotRelative(Rotation2d.ZERO));
        assertSpeeds(2, 1, 3, true, new SwerveSpeeds(2, 1, 3, false).getAsFieldRelative(Rotation2d.ZERO));
    }

    @Test
    void convertingToTheSameFrameIsACopy() {
        SwerveSpeeds fieldRelative = new SwerveSpeeds(2, 1, 3, true);
        assertSpeeds(2, 1, 3, true, fieldRelative.getAsFieldRelative(Rotation2d.fromDegrees(37)));
        SwerveSpeeds robotRelative = new SwerveSpeeds(2, 1, 3, false);
        assertSpeeds(2, 1, 3, false, robotRelative.getAsRobotRelative(Rotation2d.fromDegrees(37)));
    }

    @Test
    void roundTripReturnsTheOriginal() {
        Rotation2d angle = Rotation2d.fromDegrees(123);
        SwerveSpeeds original = new SwerveSpeeds(1.5, -0.7, 2, false);
        assertSpeeds(1.5, -0.7, 2, false, original.getAsFieldRelative(angle).getAsRobotRelative(angle));
    }

    @Test
    void getAsPicksTheFrame() {
        SwerveSpeeds robotRelative = new SwerveSpeeds(1, 0, 0, false);
        assertTrue(robotRelative.getAs(true, Rotation2d.CCW_90DEG).fieldRelative);
        assertSpeeds(0, 1, 0, true, robotRelative.getAs(true, Rotation2d.CCW_90DEG));
        assertSpeeds(1, 0, 0, false, robotRelative.getAs(false, Rotation2d.CCW_90DEG));
    }

    @Test
    void equalsComparesEveryFieldIncludingTheFrame() {
        assertEquals(new SwerveSpeeds(1, 2, 3, true), new SwerveSpeeds(1, 2, 3, true));
        assertNotEquals(new SwerveSpeeds(1, 2, 3, true), new SwerveSpeeds(1, 2, 3, false));
        assertNotEquals(new SwerveSpeeds(1, 2, 3, true), new SwerveSpeeds(1, 2, 4, true));
        assertFalse(new SwerveSpeeds().equals(null));
    }

    @Test
    void structRoundTrips() {
        var struct = SwerveSpeeds.struct;
        ByteBuffer buffer = ByteBuffer.allocate(struct.getSize()).order(ByteOrder.LITTLE_ENDIAN);
        struct.pack(buffer, new SwerveSpeeds(1.25, -2.5, 3.75, true));
        assertEquals(struct.getSize(), buffer.position(), "pack must write exactly getSize() bytes");

        buffer.flip();
        assertSpeeds(1.25, -2.5, 3.75, true, struct.unpack(buffer));
    }
}
