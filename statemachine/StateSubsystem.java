package frc.lib.NinjasLib.statemachine;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.NinjasLib.commands.StateEndCommand;

import java.util.function.BooleanSupplier;

/**
 * A subsystem that says what it does in the states of the robot. Extend it instead of {@link SubsystemBase}, and
 * add the state commands, at-state conditions and state ends in the constructor:
 * <pre>{@code
 * addStateCommand(CLOSED, close());
 * addAtState(CLOSED, this::isClosed);
 * }</pre>
 * Everything is added to {@link StateMachine} under this subsystem, so the machine knows which subsystem it is
 * waiting for. Edges are not defined here, see {@link StateMachine#addEdge}.
 *
 * @param <StateEnum> The enum type of the states of the robot.
 */
public abstract class StateSubsystem<StateEnum extends Enum<StateEnum>> extends SubsystemBase {
    /**
     * Set what this subsystem does in a state. The command starts when a transition to the state starts, and is
     * cancelled when a transition to another state starts. Calling it again for the same state adds a parallel command.
     *
     * @param state The state.
     * @param command What this subsystem does to get to the state and stay in it.
     */
    protected void addStateCommand(StateEnum state, Command command) {
        StateMachine.addStateCommand(this, state, command);
    }

    /**
     * Set how to know this subsystem reached a state. The robot reaches the state when all its subsystems did.
     *
     * @param state The state.
     * @param condition True when this subsystem is at the state.
     */
    protected void addAtState(StateEnum state, BooleanSupplier condition) {
        StateMachine.addAtState(this, state, condition);
    }

    /**
     * Set a state command that is an action with an end. This subsystem reaches the state when it finishes.
     *
     * @param state The state.
     * @param command The action, must finish by itself.
     */
    protected void addStateAction(StateEnum state, Command command) {
        StateMachine.addStateAction(this, state, command);
    }

    /**
     * Move the whole robot to another state when a condition is true.
     *
     * @param state The state to leave.
     * @param condition When to leave it.
     * @param nextState The state to go to. There must be an edge to it.
     */
    protected void addStateEnd(StateEnum state, BooleanSupplier condition, StateEnum nextState) {
        StateMachine.addStateEnd(this, state, condition, nextState);
    }

    /**
     * Move the whole robot to another state after some time in the state.
     *
     * @param state The state to leave.
     * @param time How long to stay in it, from when it was reached.
     * @param nextState The state to go to. There must be an edge to it.
     */
    protected void addStateEnd(StateEnum state, Time time, StateEnum nextState) {
        StateMachine.addStateEnd(this, state, time, nextState);
    }

    /**
     * Move the whole robot to another state when a sequence of waits finishes.
     *
     * @param state The state to leave.
     * @param waitCommand The waits. It must not move hardware.
     * @param nextState The state to go to. There must be an edge to it.
     */
    protected void addStateEnd(StateEnum state, StateEndCommand waitCommand, StateEnum nextState) {
        StateMachine.addStateEnd(this, state, waitCommand, nextState);
    }
}
