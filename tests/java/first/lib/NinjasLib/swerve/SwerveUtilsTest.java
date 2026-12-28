package first.lib.NinjasLib.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** {@link SwerveUtils}: module optimization and the drive acceleration limiters. Pure math, no simulation. */
class SwerveUtilsTest {
    private static final double TOLERANCE = 1e-9;

    private static void assertAngle(double expectedDegrees, Rotation2d actual) {
        assertEquals(0, Rotation2d.fromDegrees(expectedDegrees).minus(actual).getDegrees(), 1e-6,
            "expected " + expectedDegrees + " deg but was " + actual.getDegrees() + " deg");
    }

    private static void assertTranslation(double x, double y, Translation2d actual) {
        assertEquals(x, actual.getX(), 1e-6, "x of " + actual);
        assertEquals(y, actual.getY(), 1e-6, "y of " + actual);
    }

    @Nested
    class OptimizeModuleState {
        /** current angle, wanted angle, wanted speed -> resulting angle and speed */
        @ParameterizedTest(name = "at {0} deg, want {1} deg at {2} -> {3} deg at {4}")
        @CsvSource({
            "0,   30,  2,  30,  2",   // small turn: kept
            "0,   90,  2,  90,  2",   // exactly 90: kept
            "0,   170, 2,  350, -2",  // 170 away: turn -10 and drive backwards
            "0,   200, 2,  20,  -2",  // 200 away (-160): turn +20 and drive backwards
            "0,   180, 3,  0,   -3",  // straight behind: don't turn, reverse
            "350, 10,  2,  10,  2",   // across the 0/360 wrap: a 20 degree turn
            "10,  350, 2,  350, 2",
            "90,  -90, 1,  90,  -1",
            "45,  -30, 2,  330, 2",   // -30 is the same as 330
        })
        void optimizesTheShortestWay(double current, double wanted, double speed, double expectedAngle, double expectedSpeed) {
            SwerveModuleVelocity result = SwerveUtils.optimizeModuleState(
                new SwerveModuleVelocity(speed, Rotation2d.fromDegrees(wanted)), Rotation2d.fromDegrees(current));

            assertAngle(expectedAngle, result.angle);
            assertEquals(expectedSpeed, result.velocity, TOLERANCE);
        }

        @Test
        void neverTurnsMoreThan90Degrees() {
            for (int current = -180; current < 360; current += 15) {
                for (int wanted = -180; wanted < 360; wanted += 15) {
                    SwerveModuleVelocity result = SwerveUtils.optimizeModuleState(
                        new SwerveModuleVelocity(1, Rotation2d.fromDegrees(wanted)), Rotation2d.fromDegrees(current));
                    double turn = Math.abs(result.angle.minus(Rotation2d.fromDegrees(current)).getDegrees());

                    assertTrue(turn <= 90 + 1e-6, current + " -> " + wanted + " turned " + turn);
                    // The wheel still pushes the robot the wanted way: same velocity vector.
                    Translation2d wantedVector = new Translation2d(1, Rotation2d.fromDegrees(wanted));
                    Translation2d resultVector = new Translation2d(result.velocity, result.angle);
                    assertTranslation(wantedVector.getX(), wantedVector.getY(), resultVector);
                }
            }
        }
    }

    @Nested
    class ForwardAndSkidLimit {
        private final double inf = Double.POSITIVE_INFINITY;

        @Test
        void noLimitsPassTheWantedVelocityThrough() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(1, 0), new Translation2d(-3, 2), inf, inf, 5);
            assertTranslation(-3, 2, result);
        }

        @Test
        void noLimitsAtMaxSpeedDoNotProduceNaN() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(5, 0), new Translation2d(4, 1), inf, inf, 5);
            assertTranslation(4, 1, result);
        }

        @Test
        void skidLimitCapsTheChangePerLoop() {
            // 10 m/s^2 for one 20 ms loop = 0.2 m/s
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(), new Translation2d(5, 0), inf, 10, 5);
            assertTranslation(0.2, 0, result);
        }

        @Test
        void skidLimitKeepsTheDirectionOfTheChange() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(), new Translation2d(3, 4), inf, 10, 5);
            assertTranslation(0.12, 0.16, result);
        }

        @Test
        void forwardLimitShrinksWithSpeed() {
            // at half of max speed only half of the forward acceleration is allowed: 5 m/s^2 -> +0.1 m/s
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(2, 0), new Translation2d(4, 0), 10, inf, 4);
            assertTranslation(2.1, 0, result);
        }

        @Test
        void noForwardAccelerationAtMaxSpeed() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(4, 0), new Translation2d(5, 0), 10, inf, 4);
            assertTranslation(4, 0, result);
        }

        @Test
        void slowingDownIsNotLimitedByTheForwardLimit() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(2, 0), new Translation2d(0, 0), 1, inf, 4);
            assertTranslation(0, 0, result);
        }

        @Test
        void sidewaysChangeIsNotLimitedByTheForwardLimit() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(2, 0), new Translation2d(2, 2), 1, inf, 4);
            assertTranslation(2, 2, result);
        }

        @Test
        void fromStandstillTheForwardLimitUsesTheWantedDirection() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(), new Translation2d(0, 3), 10, inf, 4);
            assertTranslation(0, 0.2, result);
        }

        @Test
        void standingStillGivesZeroNotNaN() {
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(), new Translation2d(), 10, 10, 4);
            assertTranslation(0, 0, result);
        }

        @Test
        void bothLimitsTogether() {
            // forward allows 5 m/s^2 (+0.1), then skid caps the total to 2 m/s^2 (+0.04)
            Translation2d result = SwerveUtils.limitForwardAndSkidAcceleration(
                new Translation2d(2, 0), new Translation2d(4, 0), 10, 2, 4);
            assertTranslation(2.04, 0, result);
        }
    }

    @Nested
    class SeparateLimits {
        @Test
        void skidLimit() {
            assertTranslation(0.2, 0, SwerveUtils.limitSkidAcceleration(new Translation2d(), new Translation2d(5, 0), 10));
            assertTranslation(1, 1, SwerveUtils.limitSkidAcceleration(new Translation2d(1, 0), new Translation2d(1, 1), 100));
        }

        @Test
        void forwardLimit() {
            assertTranslation(2.1, 0, SwerveUtils.limitForwardAcceleration(new Translation2d(2, 0), new Translation2d(4, 0), 10, 4));
            assertTranslation(4, 0, SwerveUtils.limitForwardAcceleration(new Translation2d(4, 0), new Translation2d(5, 0), 10, 4));
            assertTranslation(0, 0, SwerveUtils.limitForwardAcceleration(new Translation2d(2, 0), new Translation2d(), 10, 4));
        }

        /**
         * Standing still, the direction is 0 / 0 = NaN inside limitForwardAcceleration, but NaN never
         * exceeds the limit, so it doesn't leak into the result.
         */
        @Test
        void forwardLimitStandingStillGivesZeroNotNaN() {
            Translation2d result = SwerveUtils.limitForwardAcceleration(new Translation2d(), new Translation2d(), 10, 4);
            assertFalse(Double.isNaN(result.getX()) || Double.isNaN(result.getY()), "got " + result);
            assertTranslation(0, 0, result);
        }
    }
}
