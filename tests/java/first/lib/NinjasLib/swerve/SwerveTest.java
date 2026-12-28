package first.lib.NinjasLib.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import first.lib.NinjasLib.localization.RobotPose;
import first.lib.NinjasLib.swerve.constants.SwerveConstants;
import first.lib.NinjasLib.testutil.SimSupport;
import first.lib.NinjasLib.testutil.SwerveTestConstants;

/**
 * The whole simulated drivetrain: {@link Swerve} with four {@code SwerveModuleIOSim} modules, the
 * simulated gyro and {@link RobotPose} odometry. Time is paused and stepped 20 ms per loop, so the
 * rate limiters and odometry see exactly one robot loop each time.
 */
class SwerveTest {
    private static final double SPEED_TOLERANCE = 0.05;
    private static final double ANGLE_TOLERANCE_DEGREES = 1;

    private SwerveConstants constants;
    private Swerve swerve;

    @BeforeAll
    static void startSim() {
        SimSupport.start();
    }

    @BeforeEach
    void setUp() {
        SimSupport.pauseTime();
        constants = SwerveTestConstants.swerve();
    }

    @AfterEach
    void tearDown() {
        Swerve.setInstance(null);
        RobotPose.setInstance(null);
        SimSupport.resumeTime();
    }

    /** Builds the swerve and its {@link RobotPose} from {@link #constants}, as a robot would. */
    private void build() {
        swerve = new Swerve(constants);
        Swerve.setInstance(swerve);
        RobotPose.setInstance(new RobotPose(constants.chassis.kinematics, null, null));
        // A robot's first loop comes a little after construction. Without this, rate limiters built
        // with an infinite rate see 0 s elapsed and compute infinity * 0 = NaN.
        SimSupport.stepTime(0.02);
    }

    /** One robot loop: drive, then periodic, then advance the clock 20 ms. */
    private void loop(SwerveSpeeds input) {
        swerve.drive(input);
        swerve.periodic();
        SimSupport.stepTime(0.02);
    }

    private void drive(SwerveSpeeds input, double seconds) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++)
            loop(input);
    }

    private static SwerveSpeeds robotRelative(double vx, double vy, double omega) {
        return new SwerveSpeeds(vx, vy, omega, false);
    }

    private static void assertDegrees(double expected, Rotation2d actual) {
        assertEquals(0, Rotation2d.fromDegrees(expected).minus(actual).getDegrees(), ANGLE_TOLERANCE_DEGREES,
            "expected " + expected + " deg but was " + actual.getDegrees() + " deg");
    }

    /** A wheel at angle a with speed v pushes the same way as one at a + 180 with speed -v. */
    private static void assertWheelPush(double speed, double degrees, SwerveModuleVelocity actual) {
        Translation2d push = new Translation2d(actual.velocity, actual.angle);
        Translation2d wanted = new Translation2d(speed, Rotation2d.fromDegrees(degrees));
        assertEquals(0, push.getDistance(wanted), SPEED_TOLERANCE,
            "wheel pushes " + push + " instead of " + wanted + " (" + actual + ")");
    }

    private static void assertSpeeds(double vx, double vy, double omega, SwerveSpeeds actual) {
        assertEquals(vx, actual.vx, SPEED_TOLERANCE, "vx of " + actual);
        assertEquals(vy, actual.vy, SPEED_TOLERANCE, "vy of " + actual);
        assertEquals(omega, actual.omega, SPEED_TOLERANCE, "omega of " + actual);
    }

    @Nested
    class Driving {
        @BeforeEach
        void setUp() {
            build();
        }

        @Test
        void forwardPointsEveryWheelForwardAtTheCommandedSpeed() {
            drive(robotRelative(2, 0, 0), 1);

            for (SwerveModuleVelocity wheel : swerve.getModuleStates())
                assertWheelPush(2, 0, wheel);
            assertSpeeds(2, 0, 0, swerve.getSpeeds());
            assertEquals(new SwerveSpeeds(2, 0, 0, false), swerve.getWantedSpeeds());
        }

        @Test
        void sidewaysPointsEveryWheelLeft() {
            drive(robotRelative(0, 1.5, 0), 1);

            for (SwerveModuleVelocity wheel : swerve.getModuleStates())
                assertWheelPush(1.5, 90, wheel);
            assertSpeeds(0, 1.5, 0, swerve.getSpeeds());
        }

        @Test
        void forwardMovesTheOdometry() {
            drive(robotRelative(2, 0, 0), 1);

            Pose2d pose = RobotPose.get().getRobotPose();
            // starts at the default robotStartPose (3, 3); the wheels need ~0.1 s to spin up
            assertEquals(5, pose.getX(), 0.15, "x after 1 s at 2 m/s from x = 3");
            assertEquals(3, pose.getY(), 0.02);
            assertDegrees(0, pose.getRotation());
        }

        @Test
        void spinningInPlaceTurnsTheGyroAndTheWheelsTangentially() {
            double omega = 2;
            drive(robotRelative(0, 0, omega), 1);

            // each wheel is 0.3 * sqrt(2) m from the center
            double wheelSpeed = omega * Math.hypot(SwerveTestConstants.CHASSIS_SIZE / 2, SwerveTestConstants.CHASSIS_SIZE / 2);
            SwerveModuleVelocity[] wheels = swerve.getModuleStates();
            assertWheelPush(wheelSpeed, 135, wheels[0]);  // front left
            assertWheelPush(wheelSpeed, 45, wheels[1]);   // front right
            assertWheelPush(wheelSpeed, -135, wheels[2]); // back left
            assertWheelPush(wheelSpeed, -45, wheels[3]);  // back right
            assertSpeeds(0, 0, omega, swerve.getSpeeds());

            double yaw = swerve.getGyro().getYaw().getRadians();
            assertEquals(omega, yaw, 0.15, "the simulated gyro follows the wheels (1 s at 2 rad/s)");
            assertEquals(0, RobotPose.get().getRobotPose().getRotation().minus(swerve.getGyro().getYaw()).getRadians(), 0.01,
                "odometry heading follows the gyro");
            assertEquals(3, RobotPose.get().getRobotPose().getX(), 0.02, "spinning in place doesn't move the robot");
            assertEquals(3, RobotPose.get().getRobotPose().getY(), 0.02);
        }

        @Test
        void fieldRelativeIsTurnedIntoRobotRelativeByTheGyro() {
            swerve.getGyro().resetYaw(Rotation2d.CCW_90DEG);
            swerve.periodic();

            // field "forward" while the robot faces left is the robot's right
            drive(new SwerveSpeeds(1, 0, 0, true), 1);

            assertSpeeds(0, -1, 0, swerve.getSpeeds());
            assertSpeeds(0, -1, 0, swerve.getWantedSpeeds());
        }

        @Test
        void stopStopsTheWheels() {
            drive(robotRelative(2, 0, 0), 1);
            for (int i = 0; i < 25; i++) {
                swerve.stop();
                swerve.periodic();
                SimSupport.stepTime(0.02);
            }

            assertSpeeds(0, 0, 0, swerve.getSpeeds());
        }

        @Test
        void wheelSpeedsAreDesaturatedKeepingTheMotion() {
            // full speed forward while spinning: the outer wheels would need more than max speed
            double maxSpeed = SwerveTestConstants.MAX_SPEED;
            drive(robotRelative(maxSpeed, 0, 5), 1.5);

            for (SwerveModuleVelocity wheel : swerve.getModuleStates())
                assertTrue(Math.abs(wheel.velocity) <= maxSpeed * 1.01, "wheel at " + wheel.velocity);
            SwerveSpeeds speeds = swerve.getSpeeds();
            assertEquals(maxSpeed / 5, speeds.vx / speeds.omega, 0.1 * maxSpeed / 5,
                "desaturation scales every wheel equally, keeping the vx : omega ratio (" + speeds + ")");
        }

        @Test
        void lockWheelsToXTurnsTheWheelsIntoAnX() {
            for (int i = 0; i < 25; i++) {
                swerve.lockWheelsToX();
                swerve.periodic();
                SimSupport.stepTime(0.02);
            }

            SwerveModuleVelocity[] wheels = swerve.getModuleStates();
            assertDegrees(45, wheels[0].angle);
            assertDegrees(-45, wheels[1].angle);
            assertDegrees(-45, wheels[2].angle);
            assertDegrees(45, wheels[3].angle);
            for (SwerveModuleVelocity wheel : wheels)
                assertEquals(0, wheel.velocity, SPEED_TOLERANCE);
        }

        @Test
        @Disabled("Library bug: with the default infinite rotationAccelerationLimit, calling drive() twice at the "
            + "same timestamp throws IllegalArgumentException (min is NaN): the SlewRateLimiter computes "
            + "infinity * 0 s. Rare on a robot, but it happens in simulation tests with paused time. Enable once "
            + "Swerve skips the limiter when the limit is infinite.")
        void drivingTwiceInTheSameLoopWorks() {
            swerve.drive(robotRelative(1, 0, 1));
            swerve.drive(robotRelative(1, 0, 1));
            assertSpeeds(1, 0, 1, swerve.getWantedSpeeds());
        }

        @Test
        void odometryFrequencyIs50HzWithoutTheOdometryThread() {
            assertEquals(50, swerve.getOdometryFrequency());
        }

        @Test
        void odometryTwistIsTheDistanceSinceTheLastCall() {
            assertEquals(new Translation2d(), swerve.getOdometryTwist(), "the first call only remembers the positions");

            drive(robotRelative(2, 0, 0), 0.5);
            swerve.getOdometryTwist();
            drive(robotRelative(2, 0, 0), 0.5);
            Translation2d twist = swerve.getOdometryTwist();

            assertEquals(1, twist.getX(), 0.05, "0.5 s at 2 m/s");
            assertEquals(0, twist.getY(), 0.02);
        }
    }

    @Nested
    class Limits {
        @Test
        void speedLimitCapsTheSpeedKeepingTheDirection() {
            constants.speeds.withSpeedLimits(1, Double.POSITIVE_INFINITY);
            build();

            loop(robotRelative(3, 4, 0));

            assertSpeeds(0.6, 0.8, 0, swerve.getWantedSpeeds());
        }

        @Test
        void rotationSpeedLimitCapsOmegaBothWays() {
            constants.speeds.withSpeedLimits(Double.POSITIVE_INFINITY, 2);
            build();

            loop(robotRelative(0, 0, 5));
            assertEquals(2, swerve.getWantedSpeeds().omega, 1e-9);
            loop(robotRelative(0, 0, -5));
            assertEquals(-2, swerve.getWantedSpeeds().omega, 1e-9);
        }

        @Test
        void limitsCanBeChangedWhileRunning() {
            build();
            swerve.setSpeedLimit(1);
            swerve.setRotationSpeedLimit(0.5);

            loop(robotRelative(3, 0, 3));

            assertSpeeds(1, 0, 0.5, swerve.getWantedSpeeds());
        }

        @Test
        void skidAccelerationRampsTheSpeed() {
            constants.speeds.withAccelerationLimits(5, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
            build();

            drive(robotRelative(3, 0, 0), 0.2);
            assertEquals(1, swerve.getWantedSpeeds().vx, 1e-6, "5 m/s^2 for 0.2 s");

            drive(robotRelative(3, 0, 0), 0.6);
            assertEquals(3, swerve.getWantedSpeeds().vx, 1e-6, "reaches the target and stays there");
        }

        @Test
        void setMaxSkidAccelerationWhileRunning() {
            build();
            swerve.setMaxSkidAcceleration(10);

            loop(robotRelative(3, 0, 0));

            assertEquals(0.2, swerve.getWantedSpeeds().vx, 1e-6);
        }

        @Test
        void forwardAccelerationRampsSlowerNearMaxSpeed() {
            build();
            swerve.setMaxForwardAcceleration(10);

            drive(robotRelative(SwerveTestConstants.MAX_SPEED, 0, 0), 0.2);
            double first = swerve.getWantedSpeeds().vx;
            drive(robotRelative(SwerveTestConstants.MAX_SPEED, 0, 0), 0.2);
            double second = swerve.getWantedSpeeds().vx - first;

            assertTrue(first > 0 && second > 0, "speeds up: " + first + ", +" + second);
            assertTrue(second < first, "the second 0.2 s gains less (" + second + ") than the first (" + first + ")");
        }

        @Test
        void rotationAccelerationRampsOmega() {
            constants.speeds.withAccelerationLimits(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, 10);
            build();

            // the limiter sees the time since its last call; the first call starts its clock
            loop(robotRelative(0, 0, 0));
            drive(robotRelative(0, 0, 3), 0.1);

            assertEquals(1, swerve.getWantedSpeeds().omega, 0.21, "10 rad/s^2 for about 0.1 s");
        }

        @Test
        void setRotationAccelerationLimitKeepsTheCurrentOmega() {
            build();
            drive(robotRelative(0, 0, 2), 0.1);
            assertEquals(2, swerve.getWantedSpeeds().omega, 1e-9);

            swerve.setRotationAccelerationLimit(10);
            drive(robotRelative(0, 0, 0), 0.1);

            assertEquals(1, swerve.getWantedSpeeds().omega, 0.21, "slows down from 2 at 10 rad/s^2, not from 0");
        }
    }

    @Nested
    class AutoLock {
        @BeforeEach
        void setUp() {
            constants.special.withAutoLock(5);
            build();
        }

        @Test
        void locksAfterEnoughFramesWithoutInput() {
            drive(robotRelative(1, 0, 0), 0.5);
            drive(robotRelative(0, 0, 0), 1);

            SwerveModuleVelocity[] wheels = swerve.getModuleStates();
            assertDegrees(45, wheels[0].angle);
            assertDegrees(-45, wheels[1].angle);
            assertEquals(new SwerveSpeeds(), swerve.getWantedSpeeds());
        }

        @Test
        void doesNotLockBeforeEnoughFrames() {
            drive(robotRelative(0, 0, 0), 0.06); // 3 frames
            for (SwerveModuleVelocity wheel : swerve.getModuleStates())
                assertDegrees(0, wheel.angle);
        }

        @Test
        void realInputUnlocks() {
            drive(robotRelative(0, 0, 0), 1);
            drive(robotRelative(2, 0, 0), 1);

            for (SwerveModuleVelocity wheel : swerve.getModuleStates())
                assertWheelPush(2, 0, wheel);
        }
    }

    @Nested
    class StartPose {
        @Test
        void startPoseIsAppliedOnTheFirstPeriodicOnly() {
            constants.special.withRobotStartPose(new Pose2d(1, 2, Rotation2d.CCW_90DEG));
            build();

            swerve.periodic();
            Pose2d pose = RobotPose.get().getRobotPose();
            assertEquals(1, pose.getX(), 1e-6);
            assertEquals(2, pose.getY(), 1e-6);
            assertDegrees(90, pose.getRotation());

            RobotPose.get().setRobotPose(new Pose2d(7, 7, Rotation2d.ZERO));
            swerve.periodic();
            assertEquals(7, RobotPose.get().getRobotPose().getX(), 1e-6, "not applied again");
        }
    }

    @Nested
    class NotSetUp {
        @Test
        void getWithoutAnInstanceReturnsAHarmlessSwerve() {
            Swerve.setInstance(null);
            Swerve disabled = Swerve.get();

            disabled.drive(robotRelative(1, 0, 0));
            disabled.stop();
            disabled.periodic();

            assertEquals(new SwerveSpeeds(), disabled.getSpeeds());
            assertEquals(new SwerveSpeeds(), disabled.getWantedSpeeds());
            assertEquals(0, disabled.getModuleStates().length);
            assertEquals(0, disabled.getModulePositions().length);
            assertEquals(new Translation2d(), disabled.getOdometryTwist());
            assertEquals(50, disabled.getOdometryFrequency());
            assertNull(disabled.getGyro());
        }

        @Test
        @Disabled("Library bug: lockWheelsToX() reads constants.modules.openLoop before setModuleStates checks "
            + "'disabled', so on the placeholder Swerve.get() returns when no instance is set it throws "
            + "NullPointerException. Enable once lockWheelsToX returns early when disabled.")
        void lockWheelsToXOnAHarmlessSwerveDoesNothing() {
            Swerve.setInstance(null);
            Swerve.get().lockWheelsToX();
        }

        @Test
        void getReturnsTheInstance() {
            build();
            assertTrue(Swerve.get() == swerve);
        }
    }
}
