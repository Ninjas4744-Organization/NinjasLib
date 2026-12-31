package frc.lib.NinjasLib.statemachine;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.NinjasLib.commands.StateEndCommand;

import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * The state machine of the robot. There is one, like WPILib's {@code CommandScheduler}, and everything is done
 * through the static methods of this class: nothing to create, register or implement.
 * <p>
 * The states are the values of one enum. The machine is created by the first call that names a state, and
 * starts in the first value of the enum. The edges are defined in one place, usually {@code RobotContainer}:
 * <pre>{@code
 * StateMachine.addEdge(States.IDLE, States.INTAKE);
 * }</pre>
 * What happens in each state is defined by the subsystems, which extend {@link StateSubsystem}.
 * <p>
 * Methods that don't name a state throw {@link IllegalStateException} before the machine was created.
 */
public final class StateMachine {
    private StateMachine() {}

    /** Allows the transition from start to end. */
    public static <S extends Enum<S>> void addEdge(S start, S end) {
        machine(start).addEdge(start, end);
    }

    /** Allows the transition from every start state to every end state. */
    public static <S extends Enum<S>> void addEdge(List<S> start, List<S> end) {
        machine(start.get(0)).addEdge(start, end);
    }

    /** Allows the transition from every start state to end. */
    public static <S extends Enum<S>> void addEdge(List<S> start, S end) {
        machine(end).addEdge(start, end);
    }

    /** Allows the transition from start to every end state. */
    public static <S extends Enum<S>> void addEdge(S start, List<S> end) {
        machine(start).addEdge(start, end);
    }

    /** Allows the transitions in both directions. */
    public static <S extends Enum<S>> void addBiEdge(S first, S second) {
        machine(first).addBiEdge(first, second);
    }

    /** Allows the transitions in both directions. */
    public static <S extends Enum<S>> void addBiEdge(List<S> first, List<S> second) {
        machine(first.get(0)).addBiEdge(first, second);
    }

    /** Allows the transitions in both directions. */
    public static <S extends Enum<S>> void addBiEdge(List<S> first, S second) {
        machine(second).addBiEdge(first, second);
    }

    /** Allows the transitions in both directions. */
    public static <S extends Enum<S>> void addBiEdge(S first, List<S> second) {
        machine(first).addBiEdge(first, second);
    }

    /** Allows the transition to end from every other state. */
    public static <S extends Enum<S>> void addOmniEdge(S end) {
        machine(end).addOmniEdge(end);
    }

    /** What the hardware does in the state. Several commands of one state run in parallel. */
    public static <S extends Enum<S>> void addStateCommand(SubsystemBase subsystem, S state, Command command) {
        machine(state).addStateCommand(subsystem, state, command);
    }

    /** How to know the state was reached. All the conditions of a state must be true. */
    public static <S extends Enum<S>> void addAtState(SubsystemBase subsystem, S state, BooleanSupplier condition) {
        machine(state).addAtState(subsystem, state, condition);
    }

    /** A state command that runs once; the state is reached when it finishes. */
    public static <S extends Enum<S>> void addStateAction(SubsystemBase subsystem, S state, Command command) {
        machine(state).addStateAction(subsystem, state, command);
    }

    /** Goes to nextState once the condition is true, while in state. */
    public static <S extends Enum<S>> void addStateEnd(SubsystemBase subsystem, S state, BooleanSupplier condition, S nextState) {
        machine(state).addStateEnd(subsystem, state, condition, nextState);
    }

    /** Goes to nextState after being in state for the given time. */
    public static <S extends Enum<S>> void addStateEnd(SubsystemBase subsystem, S state, Time time, S nextState) {
        machine(state).addStateEnd(subsystem, state, time, nextState);
    }

    /** Goes to nextState once the wait command finishes, while in state. */
    public static <S extends Enum<S>> void addStateEnd(SubsystemBase subsystem, S state, StateEndCommand waitCommand, S nextState) {
        machine(state).addStateEnd(subsystem, state, waitCommand, nextState);
    }

    /** Starts a transition, if there is an edge to the state and no transition is in progress. */
    public static <S extends Enum<S>> void changeState(S state) {
        machine(state).changeState(state);
    }

    /** Starts a transition, even during another one. There must be an edge from the state being entered. */
    public static <S extends Enum<S>> void changeStateForce(S state) {
        machine(state).changeStateForce(state);
    }

    /** Jumps to the state without checking edges or conditions, and runs its command. */
    public static <S extends Enum<S>> void forceState(S state) {
        machine(state).forceState(state);
    }

    /** Sets the current state without running anything. */
    public static <S extends Enum<S>> void assumeState(S state) {
        machine(state).assumeState(state);
    }

    /** Goes to the state through the path with the fewest edges. */
    public static <S extends Enum<S>> void runStatesPath(S state) {
        machine(state).runStatesPath(state);
    }

    /** A command that runs {@link #changeState}. */
    public static <S extends Enum<S>> Command changeStateCommand(S state) {
        return machine(state).changeStateCommand(state);
    }

    /** A command that runs {@link #changeStateForce}. */
    public static <S extends Enum<S>> Command changeStateForceCommand(S state) {
        return machine(state).changeStateForceCommand(state);
    }

    /** A command that runs {@link #forceState}. */
    public static <S extends Enum<S>> Command forceStateCommand(S state) {
        return machine(state).forceStateCommand(state);
    }

    /** The current state. While transitioning, the state being left. */
    public static <S extends Enum<S>> S getCurrentState(Class<S> states) {
        return StateMachineBase.existing(states).getCurrentState();
    }

    /** The state being entered, or null. */
    public static <S extends Enum<S>> S getTargetState(Class<S> states) {
        return StateMachineBase.existing(states).getTargetState();
    }

    /** Whether a transition is in progress. */
    public static boolean isTransitioning() {
        return machine().isTransitioning();
    }

    /** Whether the current state is one of these. */
    @SafeVarargs
    public static <S extends Enum<S>> boolean isInStates(S... states) {
        return states.length == 0
            ? machine().isInStates()
            : StateMachineBase.existing(states[0].getDeclaringClass()).isInStates(states);
    }

    /** Whether there is an edge from the current state to this one. */
    public static <S extends Enum<S>> boolean canTransitionTo(S state) {
        return machine(state).canTransitionTo(state);
    }

    /** Whether there is an edge from start to end. */
    public static <S extends Enum<S>> boolean canTransitionTo(S start, S end) {
        return machine(start).canTransitionTo(start, end);
    }

    /** Whether a path started by {@link #runStatesPath} has steps left. */
    public static boolean isRunningPath() {
        return machine().isRunningPath();
    }

    /** The last state of the running path, or null. */
    public static <S extends Enum<S>> S getPathTarget(Class<S> states) {
        return StateMachineBase.existing(states).getPathTarget();
    }

    /** The remaining steps of the running path, or null. */
    public static <S extends Enum<S>> List<S> getCurrentPath(Class<S> states) {
        return StateMachineBase.existing(states).getCurrentPath();
    }

    /** Prints every state and its edges. */
    public static void printGraph() {
        machine().printGraph();
    }

    private static <S extends Enum<S>> StateMachineBase<S> machine(S state) {
        return StateMachineBase.getInstance(state.getDeclaringClass());
    }

    private static <S extends Enum<S>> StateMachineBase<S> machine() {
        return StateMachineBase.existing();
    }
}
