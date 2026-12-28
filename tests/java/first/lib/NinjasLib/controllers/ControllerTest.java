package first.lib.NinjasLib.controllers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import first.lib.NinjasLib.controllers.Controller.ControlState;
import first.lib.NinjasLib.controllers.constants.RealControllerConstants;
import first.lib.NinjasLib.testutil.FakeControllerIO;
import first.lib.NinjasLib.testutil.FakeControllerIO.Command;
import first.lib.NinjasLib.testutil.FakeControllerIO.CommandType;

/** {@link Controller}'s own logic with no limits configured, driven through a {@link FakeControllerIO}. */
class ControllerTest {
    private FakeControllerIO io;
    private Controller controller;

    @BeforeEach
    void setUp() {
        io = new FakeControllerIO();
        RealControllerConstants constants = new RealControllerConstants();
        constants.control.withPositionGoalTolerance(0.1).withVelocityGoalTolerance(0.5);
        controller = new Controller(constants, io, false);
    }

    @Test
    void startsInPercentOutputWithZeroGoal() {
        assertEquals(ControlState.PERCENT_OUTPUT, controller.getControlState());
        assertEquals(0, controller.getGoal());
        assertTrue(io.commands.isEmpty(), "constructing a controller must not command the motor");
    }

    @Test
    void setPercentSendsPercentAndKeepsGoal() {
        controller.setPosition(3);
        controller.setPercent(0.3);

        assertEquals(ControlState.PERCENT_OUTPUT, controller.getControlState());
        assertEquals(new Command(CommandType.PERCENT, 0.3), io.lastCommand());
        assertEquals(3, controller.getGoal(), "percent output doesn't change the last position/velocity goal");
    }

    @Test
    void setPositionSendsPositionAndSetsGoal() {
        controller.setPosition(5);

        assertEquals(ControlState.POSITION, controller.getControlState());
        assertEquals(5, controller.getGoal());
        assertEquals(new Command(CommandType.POSITION, 5), io.lastCommand());
    }

    @Test
    void setVelocitySendsVelocityAndSetsGoal() {
        controller.setVelocity(-2);

        assertEquals(ControlState.VELOCITY, controller.getControlState());
        assertEquals(-2, controller.getGoal());
        assertEquals(new Command(CommandType.VELOCITY, -2), io.lastCommand());
    }

    @Test
    void stopSendsStopAndSwitchesToPercentOutput() {
        controller.setVelocity(4);
        controller.stop();

        assertEquals(ControlState.PERCENT_OUTPUT, controller.getControlState());
        assertEquals(new Command(CommandType.STOP, 0), io.lastCommand());
    }

    @Test
    void eachCommandIsSentExactlyOnce() {
        controller.setPercent(0.1);
        controller.setPosition(1);
        controller.setVelocity(2);
        controller.stop();

        assertEquals(4, io.commands.size(), "commands sent: " + io.commands);
    }

    @Test
    void periodicPassesStateAndGoalToTheIO() {
        controller.setPosition(3);
        controller.periodic();

        assertEquals(1, io.periodicCalls);
        assertEquals(ControlState.POSITION, io.lastPeriodicState);
        assertEquals(3, io.lastPeriodicGoal);

        controller.setVelocity(-1);
        controller.periodic();

        assertEquals(ControlState.VELOCITY, io.lastPeriodicState);
        assertEquals(-1, io.lastPeriodicGoal);
    }

    @Test
    void atPositionGoalUsesTheTolerance() {
        controller.setPosition(1);

        io.position = 1.09;
        assertTrue(controller.atPositionGoal());
        io.position = 0.91;
        assertTrue(controller.atPositionGoal());

        io.position = 1.11;
        assertFalse(controller.atPositionGoal());
        io.position = 0.89;
        assertFalse(controller.atPositionGoal());
    }

    @Test
    void atVelocityGoalUsesTheTolerance() {
        controller.setVelocity(10);

        io.velocity = 10.4;
        assertTrue(controller.atVelocityGoal());
        io.velocity = 9.6;
        assertTrue(controller.atVelocityGoal());

        io.velocity = 10.6;
        assertFalse(controller.atVelocityGoal());
        io.velocity = 9.4;
        assertFalse(controller.atVelocityGoal());
    }

    @Test
    void sensorGettersReadFromTheIO() {
        io.position = 1;
        io.velocity = 2;
        io.acceleration = 3;
        io.output = 0.4;
        io.supplyCurrent = 5;
        io.statorCurrent = 6;

        assertEquals(1, controller.getPosition());
        assertEquals(2, controller.getVelocity());
        assertEquals(3, controller.getAcceleration());
        assertEquals(0.4, controller.getOutput());
        assertEquals(5, controller.getSupplyCurrent());
        assertEquals(6, controller.getStatorCurrent());
    }

    @Test
    void setEncoderResetsTheIOEncoder() {
        controller.setEncoder(7.5);

        assertEquals(1, io.encoderResets.size());
        assertEquals(7.5, io.encoderResets.get(0));
        assertEquals(7.5, controller.getPosition());
    }

    @Test
    void getIOReturnsTheIO() {
        assertSame(io, controller.getIO());
    }

    @Test
    void absolutePositionIsZeroWithoutACANcoder() {
        assertEquals(0, controller.getAbsolutePosition());
    }

    @Test
    void limitsAreOffWhenNoneAreConfigured() {
        assertFalse(controller.getLimit());
        assertFalse(controller.getLimit(0));
        assertFalse(controller.getLimit(5));
    }

    @Test
    void logsReflectTheController() {
        io.position = 2;
        io.velocity = 3;
        controller.setPosition(4);

        Controller.ControllerLogs logs = controller.getLogs();

        assertEquals(2, logs.Position);
        assertEquals(3, logs.Velocity);
        assertEquals(4, logs.Goal);
        assertEquals("POSITION", logs.ControlState);
    }

    @Test
    void logsStructRoundTrips() {
        Controller.ControllerLogs logs = new Controller.ControllerLogs(1, 2, 3, 0.4, 5, 6, 7, true, false, true,
            new boolean[] {true, false}, new boolean[] {false, true}, 0.25, "VELOCITY", "PIDF");

        var struct = Controller.ControllerLogs.struct;
        ByteBuffer buffer = ByteBuffer.allocate(struct.getSize()).order(ByteOrder.LITTLE_ENDIAN);
        struct.pack(buffer, logs);
        assertEquals(struct.getSize(), buffer.position(), "pack must write exactly getSize() bytes");

        buffer.flip();
        Controller.ControllerLogs unpacked = struct.unpack(buffer);

        assertEquals(1, unpacked.Position);
        assertEquals(2, unpacked.Velocity);
        assertEquals(3, unpacked.Acceleration);
        assertEquals(0.4, unpacked.Output);
        assertEquals(5, unpacked.SupplyCurrent);
        assertEquals(6, unpacked.StatorCurrent);
        assertEquals(7, unpacked.Goal);
        assertTrue(unpacked.AtPositionGoal);
        assertFalse(unpacked.AtVelocityGoal);
        assertTrue(unpacked.LimitSwitch);
        assertTrue(unpacked.LimitSwitches[0]);
        assertFalse(unpacked.LimitSwitches[1]);
        assertFalse(unpacked.LimitSwitches[4], "missing limit slots are packed as false");
        assertTrue(unpacked.LimitSwitchHolds[1]);
        assertEquals(0.25, unpacked.AbsolutePosition);
        assertEquals("VELOCITY", unpacked.ControlState);
        assertEquals("PIDF", unpacked.ControlType);
    }
}
