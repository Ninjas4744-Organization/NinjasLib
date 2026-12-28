package first.lib.NinjasLib.swerve.module;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import first.lib.NinjasLib.controllers.constants.ControlConstants;
import first.lib.NinjasLib.swerve.constants.SwerveConstants;
import first.lib.NinjasLib.testutil.SimSupport;
import first.lib.NinjasLib.testutil.SwerveTestConstants;

/**
 * {@link SwerveModuleIOSim}: one simulated swerve module (WPILib {@code DCMotorSim} physics),
 * stepped one 20 ms loop per {@link SwerveModuleIOSim#periodic()}.
 */
class SwerveModuleIOSimTest {
    private static final double SPEED_TOLERANCE = 0.05;
    private static final double ANGLE_TOLERANCE_DEGREES = 1;

    private final SwerveConstants constants = SwerveTestConstants.swerve();

    /** {@code DCMotorSim} reads the simulated battery voltage through the HAL, which must be running. */
    @BeforeAll
    static void startSim() {
        SimSupport.start();
    }

    private SwerveModuleIOSim module() {
        return new SwerveModuleIOSim(constants, constants.modules.moduleConstants[0]);
    }

    /** Commands the module every loop, like {@code Swerve.drive} does, for {@code seconds}. */
    private static SwerveModuleIO.SwerveModuleIOInputs run(SwerveModuleIOSim module, SwerveModuleVelocity wanted,
            boolean openLoop, boolean preventJittering, double seconds) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            module.setDesiredState(wanted, openLoop, preventJittering);
            module.periodic();
        }
        return module.update();
    }

    private static void assertDegrees(double expected, Rotation2d actual) {
        assertEquals(0, Rotation2d.fromDegrees(expected).minus(actual).getDegrees(), ANGLE_TOLERANCE_DEGREES,
            "expected " + expected + " deg but was " + actual.getDegrees() + " deg");
    }

    @Test
    void startsStillAndStraight() {
        SwerveModuleIO.SwerveModuleIOInputs inputs = module().update();
        assertEquals(0, inputs.moduleNumber);
        assertEquals(0, inputs.state.velocity);
        assertDegrees(0, inputs.state.angle);
        assertEquals(0, inputs.position.distance);
    }

    @Test
    void moduleNumberComesFromItsConstants() {
        assertEquals(2, new SwerveModuleIOSim(constants, constants.modules.moduleConstants[2]).update().moduleNumber);
    }

    @Test
    void openLoopReachesTheCommandedSpeedAndAngle() {
        // maxSpeed is the motor's free speed, so open loop is an exact feedforward
        SwerveModuleIO.SwerveModuleIOInputs inputs = run(module(),
            new SwerveModuleVelocity(2, Rotation2d.fromDegrees(60)), true, false, 1);

        assertEquals(2, inputs.state.velocity, SPEED_TOLERANCE);
        assertDegrees(60, inputs.state.angle);
        assertDegrees(60, inputs.absolutePosition);
    }

    @Test
    void openLoopSpeedIsProportionalToTheCommand() {
        double slow = run(module(), new SwerveModuleVelocity(1, Rotation2d.ZERO), true, false, 1).state.velocity;
        double fast = run(module(), new SwerveModuleVelocity(3, Rotation2d.ZERO), true, false, 1).state.velocity;

        assertEquals(3, fast / slow, 0.05);
    }

    @Test
    void closedLoopDrivesTowardsTheTargetAndSteers() {
        SwerveModuleIO.SwerveModuleIOInputs inputs = run(module(),
            new SwerveModuleVelocity(2, Rotation2d.fromDegrees(-60)), false, false, 1);

        // P-only control (see SwerveTestConstants.DRIVE_P) settles at about 80% of the target
        assertTrue(inputs.state.velocity > 1.5 && inputs.state.velocity < 2.05,
            "closed loop at 2 m/s settled at " + inputs.state.velocity);
        assertDegrees(-60, inputs.state.angle);
    }

    @Test
    @Disabled("Library gap: SwerveModuleIOSim's closed-loop drive uses only the drive motor's P/I/D and ignores "
        + "its feedforward (V, S), while the real TalonFX applies it. With real-robot gains (small P, kV ~2.4) "
        + "the simulated robot drives far slower than commanded. Also, IZone defaults to 0, which makes WPILib's "
        + "PIDController skip the I term entirely. Enable once the sim adds V * velocity + S * sign(velocity).")
    void closedLoopWithFeedforwardReachesTheTarget() {
        constants.modules.driveMotorConstants.real.control.controlConstants =
            ControlConstants.createPIDF(0.5, 0, 0, 0, 12 / SwerveTestConstants.MAX_SPEED, 0, 0, 0, null);

        SwerveModuleIO.SwerveModuleIOInputs inputs = run(module(),
            new SwerveModuleVelocity(2, Rotation2d.ZERO), false, false, 1);

        assertEquals(2, inputs.state.velocity, SPEED_TOLERANCE);
    }

    @Test
    void reportsTheOptimizedDesiredState() {
        SwerveModuleIOSim module = module();
        module.setDesiredState(new SwerveModuleVelocity(2, Rotation2d.fromDegrees(170)), true, false);

        SwerveModuleVelocity desired = module.update().desiredState;
        assertEquals(-2, desired.velocity, 1e-9);
        assertDegrees(-10, desired.angle);
    }

    @Test
    void wheelReversesInsteadOfTurningAround() {
        SwerveModuleIO.SwerveModuleIOInputs inputs = run(module(),
            new SwerveModuleVelocity(2, Rotation2d.fromDegrees(180)), true, false, 1);

        assertDegrees(0, inputs.state.angle);
        assertEquals(-2, inputs.state.velocity, SPEED_TOLERANCE);
    }

    /** Turns the wheel to 170 degrees in two steps of at most 90, so the optimizer doesn't reverse it. */
    private static void turnTo170(SwerveModuleIOSim module) {
        run(module, new SwerveModuleVelocity(1, Rotation2d.fromDegrees(85)), true, false, 1);
        assertDegrees(170, run(module, new SwerveModuleVelocity(1, Rotation2d.fromDegrees(170)), true, false, 1).state.angle);
    }

    @Test
    void crossingTheWrapStillEndsPushingTheWantedWay() {
        SwerveModuleIOSim module = module();
        turnTo170(module);

        SwerveModuleIO.SwerveModuleIOInputs inputs = run(module,
            new SwerveModuleVelocity(1, Rotation2d.fromDegrees(-170)), true, false, 1);

        // either 1 m/s at -170 or -1 m/s at 10: the same push
        Translation2d push = new Translation2d(inputs.state.velocity, inputs.state.angle);
        Translation2d wanted = new Translation2d(1, Rotation2d.fromDegrees(-170));
        assertEquals(0, push.getDistance(wanted), 0.05, "pushing " + push + " instead of " + wanted);
    }

    @Test
    @Disabled("Library bug: SwerveModuleIOSim.applyOutputs wraps the steering error to the shortest turn, then "
        + "builds the setpoint with Rotation2d.fromRadians(current + error).getRadians(), which wraps it back into "
        + "[-pi, pi]. When the target crosses 180 degrees the simulated wheel turns the long way (170 -> 134 -> 97 "
        + "...). Enable once steerPID gets current + error as a plain double.")
    void crossingTheWrapTurnsTheShortWay() {
        SwerveModuleIOSim module = module();
        turnTo170(module);

        for (int i = 0; i < 25; i++) {
            module.setDesiredState(new SwerveModuleVelocity(1, Rotation2d.fromDegrees(-170)), true, false);
            module.periodic();
            double angle = module.update().state.angle.getDegrees();
            assertTrue(Math.abs(angle) > 165, "loop " + i + ": the wheel swung to " + angle
                + " deg on its way from 170 to -170 (a 20 degree turn through 180)");
        }
    }

    @Test
    void jitterPreventionKeepsTheAngleAtTinySpeeds() {
        SwerveModuleIOSim module = module();
        run(module, new SwerveModuleVelocity(2, Rotation2d.fromDegrees(45)), true, true, 1);

        // jitterPreventionPercent (1%) of max speed: below it the wheel must not turn
        SwerveModuleIO.SwerveModuleIOInputs inputs = run(module,
            new SwerveModuleVelocity(0.01, Rotation2d.fromDegrees(-30)), true, true, 1);

        assertDegrees(45, inputs.state.angle);
    }

    @Test
    void withoutJitterPreventionTinySpeedsStillTurnTheWheel() {
        SwerveModuleIOSim module = module();
        run(module, new SwerveModuleVelocity(2, Rotation2d.fromDegrees(45)), true, false, 1);

        SwerveModuleIO.SwerveModuleIOInputs inputs = run(module,
            new SwerveModuleVelocity(0.01, Rotation2d.fromDegrees(-30)), true, false, 1);

        assertDegrees(-30, inputs.state.angle);
    }

    @Test
    void positionIsTheDistanceTravelled() {
        SwerveModuleIOSim module = module();
        run(module, new SwerveModuleVelocity(2, Rotation2d.ZERO), true, false, 1);
        double before = module.update().position.distance;

        SwerveModuleIO.SwerveModuleIOInputs after = run(module, new SwerveModuleVelocity(2, Rotation2d.ZERO), true, false, 1);

        assertEquals(2, after.position.distance - before, 2 * SPEED_TOLERANCE, "1 s at 2 m/s");
        assertDegrees(0, after.position.angle);
    }
}
