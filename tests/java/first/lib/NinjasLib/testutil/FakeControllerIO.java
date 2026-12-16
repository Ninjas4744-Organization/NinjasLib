package first.lib.NinjasLib.testutil;

import java.util.ArrayList;
import java.util.List;

import first.lib.NinjasLib.controllers.Controller;
import first.lib.NinjasLib.controllers.ControllerIO;

/**
 * A {@link ControllerIO} with no hardware behind it, for testing {@link Controller}'s own logic.
 * It records every command it receives and reports whatever sensor values the test sets.
 * {@link #setEncoder(double)} moves the reported position, like a real encoder reset.
 */
public class FakeControllerIO implements ControllerIO {
    /** The kind of command sent to the IO. */
    public enum CommandType { PERCENT, POSITION, VELOCITY, STOP }

    /** One command sent to the IO. */
    public record Command(CommandType type, double value) {
        @Override
        public String toString() {
            return type == CommandType.STOP ? "STOP" : type + "(" + value + ")";
        }
    }

    /** Every command received, oldest first. */
    public final List<Command> commands = new ArrayList<>();
    /** Every position passed to {@link #setEncoder(double)}, oldest first. */
    public final List<Double> encoderResets = new ArrayList<>();

    /** Reported sensor values; tests set these directly. */
    public double position, velocity, acceleration, output, supplyCurrent, statorCurrent;

    /** The arguments of the last {@link #periodic(Controller.ControlState, double)} call, or {@code null}. */
    public Controller.ControlState lastPeriodicState = null;
    public double lastPeriodicGoal = Double.NaN;
    public int periodicCalls = 0;

    /** @return the most recent command, or {@code null} if none was sent */
    public Command lastCommand() {
        return commands.isEmpty() ? null : commands.get(commands.size() - 1);
    }

    @Override
    public void applyPercent(double percent) {
        commands.add(new Command(CommandType.PERCENT, percent));
    }

    @Override
    public void applyPosition(double position) {
        commands.add(new Command(CommandType.POSITION, position));
    }

    @Override
    public void applyVelocity(double velocity) {
        commands.add(new Command(CommandType.VELOCITY, velocity));
    }

    @Override
    public void stop() {
        commands.add(new Command(CommandType.STOP, 0));
    }

    @Override
    public double getPosition() {
        return position;
    }

    @Override
    public double getVelocity() {
        return velocity;
    }

    @Override
    public double getAcceleration() {
        return acceleration;
    }

    @Override
    public double getOutput() {
        return output;
    }

    @Override
    public double getSupplyCurrent() {
        return supplyCurrent;
    }

    @Override
    public double getStatorCurrent() {
        return statorCurrent;
    }

    @Override
    public void setEncoder(double position) {
        encoderResets.add(position);
        this.position = position;
    }

    @Override
    public void periodic(Controller.ControlState controlState, double goal) {
        lastPeriodicState = controlState;
        lastPeriodicGoal = goal;
        periodicCalls++;
    }
}
