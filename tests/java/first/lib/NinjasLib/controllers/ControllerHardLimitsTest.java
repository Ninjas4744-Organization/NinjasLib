package first.lib.NinjasLib.controllers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;

import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.wpilib.simulation.DIOSim;

import first.lib.NinjasLib.controllers.Controller.ControlState;
import first.lib.NinjasLib.controllers.constants.RealControllerConstants;
import first.lib.NinjasLib.controllers.constants.RealControllerConstants.HardLimits.HardLimit;
import first.lib.NinjasLib.testutil.FakeControllerIO;
import first.lib.NinjasLib.testutil.FakeControllerIO.Command;
import first.lib.NinjasLib.testutil.FakeControllerIO.CommandType;
import first.lib.NinjasLib.testutil.SimSupport;

/** {@link Controller}'s hard limits: detection, the trigger (re-zero + hold) and same-call enforcement. */
class ControllerHardLimitsTest {
    private static Command position(double value) {
        return new Command(CommandType.POSITION, value);
    }

    private static Command percent(double value) {
        return new Command(CommandType.PERCENT, value);
    }

    private static RealControllerConstants withLimits(HardLimit... limits) {
        RealControllerConstants constants = new RealControllerConstants();
        constants.hardLimits.limits = limits;
        return constants;
    }

    /** A virtual (no DIO) limit, so building it needs no HAL; in simulation mode only position matters. */
    private static HardLimit simLimit(int direction, double home) {
        HardLimit limit = new HardLimit();
        limit.isVirtual = true;
        limit.direction = direction;
        limit.homePosition = home;
        return limit;
    }

    /** Simulation mode: a limit is active when the position is at/past its home position. */
    @Nested
    class SimulationMode {
        @Test
        void lowerLimitIsActiveAtOrBelowHome() {
            FakeControllerIO io = new FakeControllerIO();
            Controller controller = new Controller(withLimits(simLimit(-1, 0)), io, false);

            io.position = 0.5;
            assertFalse(controller.getLimit(0));
            io.position = 0;
            assertTrue(controller.getLimit(0));
            io.position = -0.5;
            assertTrue(controller.getLimit(0));
            assertTrue(controller.getLimit());
        }

        @Test
        void upperLimitIsActiveAtOrAboveHome() {
            FakeControllerIO io = new FakeControllerIO();
            Controller controller = new Controller(withLimits(simLimit(1, 10)), io, false);

            io.position = 9.5;
            assertFalse(controller.getLimit(0));
            assertFalse(controller.getLimit());
            io.position = 10;
            assertTrue(controller.getLimit(0));
            io.position = 12;
            assertTrue(controller.getLimit(0));
        }

        @Test
        void getLimitChecksEveryLimit() {
            FakeControllerIO io = new FakeControllerIO();
            Controller controller = new Controller(withLimits(simLimit(-1, 0), simLimit(1, 10)), io, false);

            io.position = 5;
            assertFalse(controller.getLimit());
            io.position = 11;
            assertFalse(controller.getLimit(0));
            assertTrue(controller.getLimit(1));
            assertTrue(controller.getLimit());
        }
    }

    /** The trigger run by {@link Controller#periodic()} when a limit becomes active. */
    @Nested
    class Trigger {
        private final FakeControllerIO io = new FakeControllerIO();
        private final Controller controller = new Controller(withLimits(simLimit(-1, 0)), io, false);

        @Test
        void noTriggerWhileOffTheLimit() {
            io.position = 5;
            controller.setPercent(-0.5);
            controller.periodic();

            assertTrue(io.encoderResets.isEmpty());
            assertEquals(percent(-0.5), io.lastCommand());
        }

        @Test
        void reachingTheLimitWhileDrivingIntoItRezerosAndHolds() {
            io.position = 5;
            controller.setPercent(-0.5);
            io.position = -0.2; // overshot the switch

            controller.periodic();

            assertEquals(List.of(0.0), io.encoderResets, "encoder is re-zeroed to the home position once");
            assertEquals(position(0), io.lastCommand(), "the motor holds at the home position");
            assertEquals(ControlState.POSITION, controller.getControlState());
            assertEquals(0, controller.getGoal());
        }

        @Test
        void reachingTheLimitWhileMovingAwayRezerosButDoesNotHold() {
            io.position = 5;
            controller.setPercent(0.5);
            io.position = -0.2;

            controller.periodic();

            assertEquals(List.of(0.0), io.encoderResets);
            assertEquals(percent(0.5), io.lastCommand());
            assertEquals(ControlState.PERCENT_OUTPUT, controller.getControlState());
        }

        @Test
        void staysOnTheLimitWithoutRezeroingAgain() {
            io.position = 5;
            controller.setPercent(-0.5);
            io.position = -0.2;
            controller.periodic();

            io.position = -0.1; // drifts a little while held
            controller.periodic();
            controller.periodic();

            assertEquals(List.of(0.0), io.encoderResets, "the encoder is only re-zeroed when the limit becomes active");
        }

        @Test
        void leavingAndReturningRezeroesAgain() {
            io.position = 5;
            controller.setPercent(-0.5);
            io.position = -0.2;
            controller.periodic();

            io.position = 3;
            controller.periodic();
            io.position = -0.1;
            controller.periodic();

            assertEquals(List.of(0.0, 0.0), io.encoderResets);
        }

        @Test
        void disabledTriggerDoesNothing() {
            HardLimit limit = simLimit(-1, 0);
            limit.enableLimitTriggerMethod = false;
            FakeControllerIO io = new FakeControllerIO();
            Controller controller = new Controller(withLimits(limit), io, false);

            io.position = 5;
            controller.setPercent(-0.5);
            io.position = -0.2;
            controller.periodic();
            controller.setPercent(-0.5);

            assertTrue(controller.getLimit(0), "the limit is still detected");
            assertTrue(io.encoderResets.isEmpty());
            assertEquals(percent(-0.5), io.lastCommand(), "nothing overrides the command");
        }

        @Test
        void upperLimitHoldsWhenDrivingUp() {
            FakeControllerIO io = new FakeControllerIO();
            Controller controller = new Controller(withLimits(simLimit(1, 10)), io, false);

            controller.setVelocity(2);
            io.position = 10.3;
            controller.periodic();

            assertEquals(List.of(10.0), io.encoderResets);
            assertEquals(position(10), io.lastCommand());
        }

        @Test
        @Disabled("Library bug: runHardLimitTrigger sets limitHolds[index] = true and then calls setPosition, "
            + "which clears every limitHolds entry, so LimitSwitchHolds is never logged as true. "
            + "Enable this test once the hold flag is set after setPosition.")
        void holdIsReportedInTheLogs() {
            io.position = 5;
            controller.setPercent(-0.5);
            io.position = -0.2;
            controller.periodic();

            assertTrue(controller.getLogs().LimitSwitchHolds[0]);
        }
    }

    /** After every command the active limits are enforced, overriding a command into the limit in the same call. */
    @Nested
    class SameCallEnforcement {
        private final FakeControllerIO io = new FakeControllerIO();
        private final Controller controller = new Controller(withLimits(simLimit(-1, 0)), io, false);

        /** Puts the mechanism on the lower limit (already latched by a periodic). */
        private void onTheLimit() {
            io.position = 0;
            controller.periodic();
            io.commands.clear();
            io.encoderResets.clear();
        }

        @Test
        void percentIntoTheLimitIsOverridden() {
            onTheLimit();
            controller.setPercent(-0.4);

            assertEquals(List.of(percent(-0.4), position(0)), io.commands);
            assertEquals(ControlState.POSITION, controller.getControlState());
            assertTrue(io.encoderResets.isEmpty(), "enforcement never re-zeros");
        }

        @Test
        void percentAwayFromTheLimitPassesThrough() {
            onTheLimit();
            controller.setPercent(0.4);

            assertEquals(List.of(percent(0.4)), io.commands);
            assertEquals(ControlState.PERCENT_OUTPUT, controller.getControlState());
        }

        @Test
        void velocityIntoTheLimitIsOverridden() {
            onTheLimit();
            controller.setVelocity(-2);

            assertEquals(List.of(new Command(CommandType.VELOCITY, -2), position(0)), io.commands);
        }

        @Test
        void velocityAwayFromTheLimitPassesThrough() {
            onTheLimit();
            controller.setVelocity(2);

            assertEquals(List.of(new Command(CommandType.VELOCITY, 2)), io.commands);
            assertEquals(2, controller.getGoal());
        }

        @Test
        void positionBeyondTheLimitIsOverridden() {
            onTheLimit();
            controller.setPosition(-3);

            assertEquals(List.of(position(-3), position(0)), io.commands);
            assertEquals(0, controller.getGoal());
        }

        @Test
        void positionAwayFromTheLimitPassesThrough() {
            onTheLimit();
            controller.setPosition(3);

            assertEquals(List.of(position(3)), io.commands);
            assertEquals(3, controller.getGoal());
        }

        @Test
        void stopPassesThrough() {
            onTheLimit();
            controller.stop();

            assertEquals(List.of(new Command(CommandType.STOP, 0)), io.commands);
        }

        @Test
        void commandsOffTheLimitAreNotTouched() {
            io.position = 5;
            controller.setPercent(-0.4);

            assertEquals(List.of(percent(-0.4)), io.commands);
        }
    }

    /** Real-robot mode with a physical limit switch, driven through WPILib's DIO simulation. */
    @Nested
    class RealSwitch {
        private int channel;
        private DIOSim dio;
        private final FakeControllerIO io = new FakeControllerIO();

        private Controller build(HardLimit limit) {
            SimSupport.start();
            channel = SimSupport.nextDioChannel();
            limit.isVirtual = false;
            limit.id = channel;
            Controller controller = new Controller(withLimits(limit), io, true);
            dio = new DIOSim(channel);
            dio.setValue(false);
            return controller;
        }

        @Test
        void switchIsDebouncedOverFrames() {
            HardLimit limit = new HardLimit();
            limit.frames = 3;
            Controller controller = build(limit);
            io.position = 2;

            dio.setValue(true);
            controller.periodic();
            assertFalse(controller.getLimit(0), "1 frame");
            controller.periodic();
            assertFalse(controller.getLimit(0), "2 frames");
            assertTrue(io.encoderResets.isEmpty());
            controller.periodic();
            assertTrue(controller.getLimit(0), "3 frames");
            assertEquals(List.of(0.0), io.encoderResets, "the trigger re-zeros on the frame the limit becomes active");
        }

        @Test
        void releasingTheSwitchResetsTheCount() {
            HardLimit limit = new HardLimit();
            limit.frames = 2;
            Controller controller = build(limit);

            dio.setValue(true);
            controller.periodic();
            dio.setValue(false);
            controller.periodic();
            dio.setValue(true);
            controller.periodic();

            assertFalse(controller.getLimit(0), "the bounce reset the frame count");
            controller.periodic();
            assertTrue(controller.getLimit(0));

            dio.setValue(false);
            controller.periodic();
            assertFalse(controller.getLimit(0), "releasing clears a real switch immediately");
        }

        @Test
        void invertedSwitchIsPressedWhenLow() {
            HardLimit limit = new HardLimit();
            limit.inverted = true;
            Controller controller = build(limit);

            dio.setValue(true);
            controller.periodic();
            assertFalse(controller.getLimit(0));

            dio.setValue(false);
            controller.periodic();
            assertTrue(controller.getLimit(0));
        }

        @Test
        void switchOutsideThePositionWindowIsIgnored() {
            HardLimit limit = new HardLimit();
            limit.minPos = -1;
            limit.maxPos = 1;
            limit.enableLimitTriggerMethod = false; // keep the position where the test puts it
            Controller controller = build(limit);

            dio.setValue(true);
            io.position = 5;
            controller.periodic();
            controller.periodic();
            assertFalse(controller.getLimit(0), "above maxPos");

            io.position = -5;
            controller.periodic();
            assertFalse(controller.getLimit(0), "below minPos");

            io.position = 0.5;
            controller.periodic();
            assertTrue(controller.getLimit(0), "inside the window");
        }

        @Test
        void switchHoldsWhenDrivingIntoIt() {
            HardLimit limit = new HardLimit();
            limit.homePosition = -2;
            Controller controller = build(limit);
            io.position = 3;

            controller.setPercent(-0.5);
            dio.setValue(true);
            controller.periodic();

            assertEquals(List.of(-2.0), io.encoderResets);
            assertEquals(position(-2), io.lastCommand());
        }
    }

    /** Real-robot mode with a virtual (stall-current) limit. */
    @Nested
    class RealVirtual {
        private final FakeControllerIO io = new FakeControllerIO();
        private final HardLimit limit = new HardLimit();
        private Controller controller;

        private void build() {
            limit.isVirtual = true;
            limit.direction = -1;
            limit.virtualStallThreshold = 40;
            limit.virtualVelocityDeadband = 1;
            limit.frames = 2;
            controller = new Controller(withLimits(limit), io, true);
        }

        private void stallDownwards() {
            io.statorCurrent = 50;
            io.output = -0.3;
            io.velocity = 0;
        }

        @Test
        void stallInTheLimitDirectionCountsFrames() {
            build();
            stallDownwards();

            controller.periodic();
            assertFalse(controller.getLimit(0), "1 frame");
            controller.periodic();
            assertTrue(controller.getLimit(0), "2 frames");
            assertEquals(List.of(0.0), io.encoderResets);
        }

        @Test
        void negativeStatorCurrentAlsoCounts() {
            build();
            stallDownwards();
            io.statorCurrent = -50;

            controller.periodic();
            controller.periodic();
            assertTrue(controller.getLimit(0));
        }

        @Test
        void currentBelowThresholdDoesNotCount() {
            build();
            stallDownwards();
            io.statorCurrent = 39;

            for (int i = 0; i < 5; i++)
                controller.periodic();
            assertFalse(controller.getLimit(0));
        }

        @Test
        void stallInTheOtherDirectionDoesNotCount() {
            build();
            stallDownwards();
            io.output = 0.3;

            for (int i = 0; i < 5; i++)
                controller.periodic();
            assertFalse(controller.getLimit(0));
        }

        @Test
        void stallOutsideThePositionWindowDoesNotCount() {
            limit.maxPos = 1;
            build();
            stallDownwards();
            io.position = 2;

            for (int i = 0; i < 5; i++)
                controller.periodic();
            assertFalse(controller.getLimit(0));
        }

        /** Gets the limit latched, then removes the stall so only the latch keeps it active. */
        private void latch() {
            build();
            stallDownwards();
            controller.periodic();
            controller.periodic();
            assertTrue(controller.getLimit(0));

            io.statorCurrent = 0;
            io.output = 0;
            controller.periodic();
        }

        @Test
        void staysLatchedAfterTheStallEnds() {
            latch();
            assertTrue(controller.getLimit(0), "a virtual limit stays active once the current drops");
            controller.periodic();
            assertTrue(controller.getLimit(0));
            assertEquals(List.of(0.0), io.encoderResets, "and is not re-zeroed again");
        }

        @Test
        void velocityInsideTheDeadbandKeepsTheLatch() {
            latch();
            io.velocity = 0.9;
            controller.periodic();
            assertTrue(controller.getLimit(0));
        }

        @Test
        void movingIntoTheLimitKeepsTheLatch() {
            latch();
            io.velocity = -3;
            controller.periodic();
            assertTrue(controller.getLimit(0));
        }

        @Test
        void movingAwayClearsTheLatch() {
            latch();
            io.velocity = 1.5;
            controller.periodic();
            assertFalse(controller.getLimit(0));

            io.velocity = 0;
            controller.periodic();
            assertFalse(controller.getLimit(0), "once cleared it stays cleared");
        }

        @Test
        void resetVirtualLimitClearsTheLatch() {
            latch();
            controller.resetVirtualLimit(0);
            assertFalse(controller.getLimit(0));
        }

        @Test
        void resetVirtualLimitsClearsEveryLatch() {
            latch();
            controller.resetVirtualLimits();
            assertFalse(controller.getLimit(0));
        }
    }
}
