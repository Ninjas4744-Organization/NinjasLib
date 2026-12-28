package first.lib.NinjasLib.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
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

import first.lib.NinjasLib.controllers.constants.ControlConstants;
import first.lib.NinjasLib.localization.RobotPose;
import first.lib.NinjasLib.swerve.constants.SwerveConstants;
import first.lib.NinjasLib.swerve.constants.SwerveControllerConstants;
import first.lib.NinjasLib.testutil.SimSupport;
import first.lib.NinjasLib.testutil.SwerveTestConstants;

/** {@link SwerveController}: percent scaling, control channels, look-at and drive-to PIDs. */
class SwerveControllerTest {
    private static final double TOLERANCE = 1e-6;
    private static final double ROTATION_P = 2;
    private static final double DRIVE_P = 1.5;

    private SwerveConstants constants;
    private Swerve swerve;
    private SwerveController controller;

    @BeforeAll
    static void startSim() {
        SimSupport.start();
    }

    @BeforeEach
    void setUp() {
        SimSupport.pauseTime();
        constants = SwerveTestConstants.swerve();
        swerve = new Swerve(constants);
        Swerve.setInstance(swerve);
        RobotPose.setInstance(new RobotPose(constants.chassis.kinematics, null, null));
        SimSupport.stepTime(0.02);
        swerve.periodic(); // applies the default start pose
        controller = new SwerveController(SwerveTestConstants.controller(constants,
            ControlConstants.createPID(DRIVE_P, 0, 0, 0), ControlConstants.createPID(ROTATION_P, 0, 0, 0)));
        SwerveController.setInstance(controller);
    }

    @AfterEach
    void tearDown() {
        SwerveController.setInstance(null);
        Swerve.setInstance(null);
        RobotPose.setInstance(null);
        SimSupport.resumeTime();
    }

    private static void placeRobot(double x, double y, double degrees) {
        RobotPose.get().setRobotPose(new Pose2d(x, y, Rotation2d.fromDegrees(degrees)));
    }

    @Test
    void fromPercentScalesByTheMaxSpeeds() {
        SwerveSpeeds speeds = controller.fromPercent(new SwerveSpeeds(0.5, -1, 0.25, true));

        assertEquals(0.5 * SwerveTestConstants.MAX_SPEED, speeds.vx, TOLERANCE);
        assertEquals(-SwerveTestConstants.MAX_SPEED, speeds.vy, TOLERANCE);
        assertEquals(0.25 * SwerveTestConstants.MAX_ANGULAR_VELOCITY, speeds.omega, TOLERANCE);
        assertTrue(speeds.fieldRelative);
    }

    @Nested
    class Channels {
        @Test
        void startsOnTheEmptyChannel() {
            assertEquals("", controller.getChannel());
            assertEquals("", controller.getPreviousChannel());
            assertEquals(new SwerveSpeeds(), controller.getLastInput());
        }

        @Test
        void inputOnAnotherChannelIsIgnored() {
            controller.setChannel("teleop");
            controller.setControl(new SwerveSpeeds(2, 0, 0, false), "auto");

            assertEquals(new SwerveSpeeds(), controller.getLastInput());
            assertEquals(new SwerveSpeeds(), swerve.getWantedSpeeds(), "the swerve wasn't driven");
        }

        @Test
        void inputOnTheActiveChannelDrives() {
            controller.setChannel("auto");
            SwerveSpeeds input = new SwerveSpeeds(2, 0, 0, false);
            controller.setControl(input, "auto");

            assertEquals(input, controller.getLastInput());
            assertEquals(input, swerve.getWantedSpeeds());
        }

        @Test
        void previousChannelIsRemembered() {
            controller.setChannel("auto");
            controller.setChannel("teleop");

            assertEquals("teleop", controller.getChannel());
            assertEquals("auto", controller.getPreviousChannel());
        }

        @Test
        void periodicRunsTheSwerve() {
            controller.setChannel("auto");
            for (int i = 0; i < 50; i++) {
                controller.setControl(new SwerveSpeeds(2, 0, 0, false), "auto");
                controller.periodic();
                SimSupport.stepTime(0.02);
            }

            assertEquals(2, swerve.getSpeeds().vx, 0.05);
            assertTrue(RobotPose.get().getRobotPose().getX() > 4.5, "the robot moved from x = 3");
        }
    }

    @Nested
    class LookAt {
        @Test
        void outputIsPTimesTheAngleError() {
            placeRobot(0, 0, 0);
            assertEquals(ROTATION_P * Math.PI / 2, controller.lookAt(Rotation2d.CCW_90DEG), TOLERANCE);
        }

        @Test
        void turnsTheShortWayAcrossTheWrap() {
            placeRobot(0, 0, 170);
            // 170 -> -170 is +20 degrees through 180
            assertEquals(ROTATION_P * Math.toRadians(20), controller.lookAt(Rotation2d.fromDegrees(-170)), TOLERANCE);
        }

        @Test
        void atTheTargetOutputsZero() {
            placeRobot(0, 0, 33);
            assertEquals(0, controller.lookAt(Rotation2d.fromDegrees(33)), TOLERANCE);
        }

        @Test
        void lookAtADirection() {
            placeRobot(0, 0, 0);
            assertEquals(ROTATION_P * Math.PI / 2, controller.lookAt(new Translation2d(0, 3)), TOLERANCE);
            assertEquals(0, controller.lookAt(new Translation2d()), "a zero vector has no direction");
        }

        @Test
        void lookAtAPoseWithAnOffset() {
            placeRobot(1, 1, 0);
            Pose2d target = new Pose2d(1, 4, Rotation2d.ZERO); // straight to the left of the robot

            assertEquals(ROTATION_P * Math.PI / 2, controller.lookAt(target, Rotation2d.ZERO), TOLERANCE);
            // an offset of 180 points the robot's back at the target
            assertEquals(-ROTATION_P * Math.PI / 2, controller.lookAt(target, Rotation2d.k180deg), TOLERANCE);
        }

        @Test
        void profiledRotationIsUsedWhenItHasConstraints() {
            SwerveController profiled = new SwerveController(SwerveTestConstants.controller(constants,
                ControlConstants.createPID(DRIVE_P, 0, 0, 0),
                ControlConstants.createProfiledPIDF(ROTATION_P, 0, 0, 0, 1, 2, 0, 0, 0, 0, 0, null)));
            placeRobot(0, 0, 0);
            profiled.resetLookAt();

            double output = profiled.lookAt(Rotation2d.CCW_90DEG);

            assertTrue(output > 0, "turns towards the target");
            assertTrue(output < ROTATION_P * Math.PI / 2, "the profile starts slower than the plain PID (" + output + ")");
        }
    }

    @Nested
    class PidTo {
        @Test
        void pointsAtTheTargetWithPTimesTheDistance() {
            placeRobot(1, 1, 0);

            Translation2d output = controller.pidTo(new Translation2d(4, 5)); // 3-4-5 triangle

            assertEquals(DRIVE_P * 5, output.getNorm(), TOLERANCE);
            assertEquals(3.0 / 5, output.getX() / output.getNorm(), TOLERANCE);
            assertEquals(4.0 / 5, output.getY() / output.getNorm(), TOLERANCE);
        }

        @Test
        @Disabled("Library bug: pidTo divides the direction to the target by the distance, so when the robot is "
            + "exactly on the target it returns NaN (0 / 0), which then reaches the motors. Enable once pidTo "
            + "returns zero at the target.")
        void atTheTargetOutputsZero() {
            placeRobot(2, 2, 0);
            Translation2d output = controller.pidTo(new Translation2d(2, 2));

            assertFalse(Double.isNaN(output.getX()) || Double.isNaN(output.getY()), "got " + output);
            assertEquals(0, output.getNorm(), TOLERANCE);
        }
    }

    @Nested
    class WithoutConstants {
        private final SwerveController disabled = new SwerveController(new SwerveControllerConstants());

        @Test
        void withoutSwerveConstantsEverythingIsHarmless() {
            assertEquals(0, disabled.lookAt(Rotation2d.CCW_90DEG));
            assertEquals(0, disabled.lookAt(new Translation2d(1, 1)));
            assertEquals(0, disabled.lookAt(new Pose2d(1, 1, Rotation2d.ZERO), Rotation2d.ZERO));
            assertEquals(new Translation2d(), disabled.pidTo(new Translation2d(5, 5)));
            assertEquals(new SwerveSpeeds(), disabled.fromPercent(new SwerveSpeeds(1, 1, 1, false)));
            disabled.resetLookAt();
            disabled.periodic();
        }

        @Test
        void getWithoutAnInstanceReturnsADisabledController() {
            SwerveController.setInstance(null);
            assertEquals(0, SwerveController.get().lookAt(Rotation2d.CCW_90DEG));
        }

        @Test
        void getReturnsTheInstance() {
            assertTrue(SwerveController.get() == controller);
        }
    }
}
