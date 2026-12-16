package first.lib.NinjasLib.controllers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.lang.reflect.Field;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.sim.CANcoderSimState;

import first.lib.NinjasLib.controllers.constants.RealControllerConstants;
import first.lib.NinjasLib.controllers.constants.RealControllerConstants.CANCoder.CANCoderMode;
import first.lib.NinjasLib.testutil.FakeControllerIO;
import first.lib.NinjasLib.testutil.SimSupport;

/**
 * {@link Controller#getAbsolutePosition()} with a CANcoder, against CTRE's CANcoder simulation.
 * The test reaches the controller's CANcoder by reflection to drive its simulated magnet.
 */
class ControllerCANcoderTest {
    private static final double TOLERANCE = 0.005;

    @BeforeAll
    static void startSim() {
        SimSupport.start();
    }

    private static RealControllerConstants withCANcoder(CANCoderMode mode) {
        RealControllerConstants constants = new RealControllerConstants();
        constants.canCoder.enable = true;
        constants.canCoder.id = SimSupport.nextCANcoderId();
        constants.canCoder.mode = mode;
        return constants;
    }

    private static CANcoder canCoderOf(Controller controller) throws ReflectiveOperationException {
        Field field = Controller.class.getDeclaredField("CANCoder");
        field.setAccessible(true);
        return (CANcoder) field.get(controller);
    }

    /** Turns the simulated magnet to {@code rawRotations} and waits for the controller to read {@code expected}. */
    private static double readAfterTurning(Controller controller, double rawRotations, double expected)
            throws ReflectiveOperationException {
        CANcoderSimState sim = canCoderOf(controller).getSimState();
        sim.setSupplyVoltage(12);
        sim.setRawPosition(rawRotations);
        SimSupport.waitUntil(() -> Math.abs(controller.getAbsolutePosition() - expected) < TOLERANCE);
        return controller.getAbsolutePosition();
    }

    @Test
    void normalModeReadsTheMagnet() throws ReflectiveOperationException {
        Controller controller = new Controller(withCANcoder(CANCoderMode.Normal), new FakeControllerIO(), false);

        assertNotNull(canCoderOf(controller), "Normal mode creates the CANcoder");
        assertEquals(0.3, readAfterTurning(controller, 0.3, 0.3), TOLERANCE);
        assertEquals(-0.2, readAfterTurning(controller, -0.2, -0.2), TOLERANCE);
    }

    @Test
    void configuredOffsetIsApplied() throws ReflectiveOperationException {
        RealControllerConstants constants = withCANcoder(CANCoderMode.Normal);
        constants.canCoder.config.MagnetSensor.MagnetOffset = 0.1;
        Controller controller = new Controller(constants, new FakeControllerIO(), false);

        assertEquals(0.35, readAfterTurning(controller, 0.25, 0.35), TOLERANCE, "absolute = raw + offset");
    }

    @Test
    void readingWrapsAtTheDiscontinuityPoint() throws ReflectiveOperationException {
        RealControllerConstants constants = withCANcoder(CANCoderMode.Normal);
        constants.canCoder.config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
        Controller controller = new Controller(constants, new FakeControllerIO(), false);

        assertEquals(-0.3, readAfterTurning(controller, 0.7, -0.3), TOLERANCE, "0.7 wraps into [-0.5, 0.5)");
    }

    @Test
    void unsignedRangeWhenTheDiscontinuityIsAtOne() throws ReflectiveOperationException {
        RealControllerConstants constants = withCANcoder(CANCoderMode.Normal);
        constants.canCoder.config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1;
        Controller controller = new Controller(constants, new FakeControllerIO(), false);

        assertEquals(0.7, readAfterTurning(controller, 0.7, 0.7), TOLERANCE, "[0, 1) range");
        assertEquals(0.8, readAfterTurning(controller, -0.2, 0.8), TOLERANCE, "-0.2 wraps to 0.8");
    }

    /** Fused/Sync CANcoders are read by the TalonFX itself, so the controller creates none of its own. */
    @ParameterizedTest
    @EnumSource(value = CANCoderMode.class, names = "Normal", mode = EnumSource.Mode.EXCLUDE)
    void nonNormalModesHaveNoControllerCANcoder(CANCoderMode mode) throws ReflectiveOperationException {
        Controller controller = new Controller(withCANcoder(mode), new FakeControllerIO(), false);

        assertNull(canCoderOf(controller));
        assertEquals(0, controller.getAbsolutePosition());
    }

    @Test
    void disabledCANcoderReadsZero() throws ReflectiveOperationException {
        RealControllerConstants constants = withCANcoder(CANCoderMode.Normal);
        constants.canCoder.enable = false;
        Controller controller = new Controller(constants, new FakeControllerIO(), false);

        assertNull(canCoderOf(controller));
        assertEquals(0, controller.getAbsolutePosition());
    }
}
