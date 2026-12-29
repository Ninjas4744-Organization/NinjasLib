package first.lib.NinjasLib.statemachine;

import org.wpilib.units.measure.Time;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import first.lib.NinjasLib.commands.BackgroundCommand;
import first.lib.NinjasLib.commands.StateEndCommand;
import first.lib.NinjasLib.util.NinjasLogger;
import org.jgrapht.Graph;
import org.jgrapht.GraphPath;
import org.jgrapht.alg.shortestpath.BFSShortestPath;
import org.jgrapht.graph.DefaultEdge;
import org.jgrapht.graph.SimpleDirectedGraph;

import java.util.Arrays;
import java.util.EnumSet;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * A state machine over a directed graph of states.
 * <p>
 * All logic lives in the states: each state may have a <b>state command</b> (what the hardware should do in it)
 * and an <b>at-state condition</b> (how to know the hardware got there). Edges carry no logic, they only say
 * which transitions are allowed.
 * <p>
 * A transition from A to B: A's state command is cancelled, B's state command starts, and the machine is
 * "transitioning" until B's at-state condition is true. B's command keeps running while the machine is in B.
 * States without an at-state condition are reached on the next loop.
 * <p>
 * Drive it with {@link #changeState} or {@link #changeStateForce} (one edge), {@link #runStatesPath} (several
 * edges), {@link #forceState} (ignore the graph) or {@link #assumeState} (only set where the robot is).
 * <p>
 * The machine behind {@link StateMachine}, which is the way to use it.
 * <p>
 * The starting state is only a label: its state command and state ends don't start until the machine enters a
 * state through a transition or {@link #forceState}. Start in a state that means "not known yet".
 * <p>
 * {@link #periodic()} checks the state ends, checks whether the target state was reached and logs the machine
 * through {@link NinjasLogger}. It runs every loop by itself because this is a {@link SubsystemBase}.
 *
 * @param <StateEnum> The enum type listing every state of this state machine.
 */
class StateMachineBase<StateEnum extends Enum<StateEnum>> extends SubsystemBase {
    private static final double kStuckWarningSeconds = 5;
    private static StateMachineBase<?> instance;

    private StateEnum currentState;
    private StateEnum targetState;

    private final Graph<StateEnum, DefaultEdge> graph;
    private final Class<StateEnum> stateEnumClass;

    private final Map<StateEnum, Map<Command, StateEnum>> stateEnds;
    private final Map<StateEnum, Command> stateCommands;
    private final Map<StateEnum, Map<SubsystemBase, BooleanSupplier>> atStateConditions;
    /** Every subsystem that added something, and the states it has a command for. */
    private final Map<SubsystemBase, Set<StateEnum>> subsystems = new LinkedHashMap<>();
    private final Map<Command, SubsystemBase> stateEndOwners = new HashMap<>();
    private final BackgroundCommand stateCommand;

    private int transitionLoops;
    private final Timer transitionTimer = new Timer();
    private boolean warnedStuck;

    private List<StateEnum> currentPath;
    private final BFSShortestPath<StateEnum, DefaultEdge> bfs;

    private final String logPrefix = "Subsystems";

    /**
     * Returns the state machine of the robot. There is only one, like WPILib's {@code CommandScheduler}:
     * the first call creates it and every later call returns the same one.
     * <p>
     * It starts with all the states of the enum and no edges, in the first state of the enum.
     *
     * @param states The enum class listing all states of the robot. The same one on every call.
     * @return The state machine.
     * @throws IllegalStateException If the state machine was created with another enum.
     */
    @SuppressWarnings("unchecked")
    public static <S extends Enum<S>> StateMachineBase<S> getInstance(Class<S> states) {
        if (instance == null)
            instance = new StateMachineBase<>(states);
        else if (instance.stateEnumClass != states)
            throw new IllegalStateException("The state machine was created with "
                + instance.stateEnumClass.getSimpleName() + ", not " + states.getSimpleName());

        return (StateMachineBase<S>) instance;
    }

    /** The created state machine, for calls that don't name a state. */
    @SuppressWarnings("unchecked")
    static <S extends Enum<S>> StateMachineBase<S> existing() {
        if (instance == null)
            throw new IllegalStateException("No state was added to the state machine yet");

        return (StateMachineBase<S>) instance;
    }

    /** For tests of the library only: the next {@link #getInstance} creates a new state machine. */
    static void resetInstance() {
        instance = null;
    }

    private StateMachineBase(Class<StateEnum> states) {
        setName("Robot"); // part of the log keys

        graph = new SimpleDirectedGraph<>(DefaultEdge.class);

        stateEnds = new HashMap<>();
        stateEnumClass = states;
        for (StateEnum state : states.getEnumConstants()) {
            graph.addVertex(state);
            stateEnds.put(state, new HashMap<>());
        }

        stateCommands = new HashMap<>();
        atStateConditions = new HashMap<>();
        stateCommand = new BackgroundCommand();

        bfs = new BFSShortestPath<>(graph);

        currentState = states.getEnumConstants()[0];
    }

    /**
     * Called periodically. Checks state end conditions and whether the target state was reached,
     * then logs the state machine data.
     */
    @Override
    public void periodic() {
        // Check state ends for current state
        if(!isTransitioning()) {
            Map<Command, StateEnum> ends = stateEnds.get(getCurrentState());
            if(ends != null) {
                for(Command end : ends.keySet()) {
                    if(end.isFinished() && canTransitionTo(ends.get(end))) {
                        NinjasLogger.logEvent("[" + getName() + "] State end condition " + getCurrentState().name() + " -> " + ends.get(end).name() + " (" + stateEndOwners.get(end).getName() + ")");
                        changeState(ends.get(end));
                        break;
                    }
                }
            }
        }

        // Check if the target state was reached
        if(isTransitioning()) {
            if (hasArrived()) {
                arrive();
            } else if (!warnedStuck && transitionTimer.hasElapsed(kStuckWarningSeconds)) {
                warnedStuck = true;
                DriverStationErrors.reportWarning("[" + getName() + "] Still not at " + targetState.name() + " after " + kStuckWarningSeconds + " seconds: waiting for " + String.join(", ", waitingFor(targetState)), false);
            }
        }

        NinjasLogger.log(logPrefix + "/" + getName() + "/State Machine/Is Transitioning", isTransitioning());
        NinjasLogger.log(logPrefix + "/" + getName() + "/State Machine/Current State", getCurrentState().name());
        NinjasLogger.log(logPrefix + "/" + getName() + "/State Machine/Target State", getTargetState() == null ? "N/A" : getTargetState().name());
        NinjasLogger.log(logPrefix + "/" + getName() + "/State Machine/Path States", currentPath == null ? new String[0] : currentPath.stream().map(Enum::name).toArray(String[]::new));

        // Which subsystems are at the state the robot is in or going to
        List<String> waitingFor = waitingFor(isTransitioning() ? targetState : currentState);
        NinjasLogger.log(logPrefix + "/" + getName() + "/State Machine/Waiting For", isTransitioning() ? waitingFor.toArray(String[]::new) : new String[0]);
        for (SubsystemBase subsystem : subsystems.keySet())
            NinjasLogger.log(logPrefix + "/" + getName() + "/State Machine/At State/" + subsystem.getName(), !waitingFor.contains(subsystem.getName()));
    }

    private boolean hasArrived() {
        if (!atStateConditions.containsKey(targetState))
            return true;

        // Give the state command and the sensor inputs one loop to update before trusting the conditions
        return transitionLoops++ > 0 && waitingFor(targetState).isEmpty();
    }

    /** The names of the subsystems whose at-state condition for the state is false. */
    List<String> waitingFor(StateEnum state) {
        return atStateConditions.getOrDefault(state, Map.of()).entrySet().stream()
            .filter(condition -> !condition.getValue().getAsBoolean())
            .map(condition -> condition.getKey().getName())
            .toList();
    }

    /** The states, other than the starting one, that the subsystem has no state command for. */
    Set<StateEnum> statesWithoutCommand(SubsystemBase subsystem) {
        Set<StateEnum> states = EnumSet.allOf(stateEnumClass);
        states.remove(stateEnumClass.getEnumConstants()[0]);
        states.removeAll(statesOf(subsystem));
        return states;
    }

    private Set<StateEnum> statesOf(SubsystemBase subsystem) {
        return subsystems.computeIfAbsent(subsystem, key -> EnumSet.noneOf(stateEnumClass));
    }

    private void arrive() {
        NinjasLogger.logEvent("[" + getName() + "] Ended transition " + getCurrentState().name() + " -> " + targetState.name());

        currentState = targetState;
        targetState = null;

        scheduleStateEnds(getCurrentState());

        if (currentPath != null) {
            changeState(currentPath.get(0), false, true);

            currentPath.remove(0);
            if (currentPath.isEmpty())
                currentPath = null;
        }
    }

    private void scheduleStateEnds(StateEnum state) {
        for(Command end : stateEnds.get(state).keySet()) {
            CommandScheduler.getInstance().schedule(end);
        }
    }

    private void cancelStateEnds() {
        if (getCurrentState() == null)
            return;

        for(Command end : stateEnds.get(getCurrentState()).keySet()) {
            end.cancel();
        }
    }

    private void startStateCommand(StateEnum state) {
        Command command = stateCommands.get(state);
        if (command != null)
            stateCommand.setNewTask(command);
        else
            stateCommand.stop();
    }

    /**
     * Tries to start a transition to the given state.
     *
     * @param wantedState The state to change the robot state to.
     * @param forceTransition Whether to transition to a robot state even though the robot is currently already transitioning to a state.
     * @param fromPath Whether this was called from a state path. If it wasn't then deletes state path.
     */
    private void changeState(StateEnum wantedState, boolean forceTransition, boolean fromPath) {
        if (!fromPath)
            currentPath = null;

        if (isTransitioning() && !forceTransition)
            return;

        StateEnum from = isTransitioning() ? getTargetState() : getCurrentState();
        if (!graph.containsEdge(from, wantedState))
            return;

        cancelStateEnds();

        // Set the target before starting the command, so a command that calls changeState sees a transition in progress
        targetState = wantedState;
        transitionLoops = 0;
        warnedStuck = false;
        transitionTimer.restart();

        NinjasLogger.logEvent("[" + getName() + "] Started " + getCurrentState().name() + " -> " + wantedState.name());
        startStateCommand(wantedState);
    }

    /**
     * Start a transition from the current state to the given state.
     * Does nothing if the machine is already transitioning or there is no edge from the current state.
     * Cancels a running path.
     *
     * @param wantedState The state to go to.
     */
    public void changeState(StateEnum wantedState) {
        changeState(wantedState, false, false);
    }

    /**
     * Start a transition even if the machine is already transitioning. The edge is checked from the target
     * state while transitioning, and from the current state otherwise. Does nothing if there is no such edge.
     * Cancels a running path.
     *
     * @param wantedState The state to go to.
     */
    public void changeStateForce(StateEnum wantedState) {
        changeState(wantedState, true, false);
    }

    /**
     * Immediately sets the robot state to the given state, ignoring the graph, and runs its state command.
     * Note that the state command may move hardware. To only tell the machine where it is, use {@link #assumeState(Enum)}.
     *
     * @param wantedState The state to force the robot into.
     */
    public void forceState(StateEnum wantedState) {
        currentPath = null;
        targetState = null;
        cancelStateEnds();

        NinjasLogger.logEvent("[" + getName() + "] Force state " + getCurrentState().name() + " -> " + wantedState.name());
        currentState = wantedState;

        scheduleStateEnds(wantedState);
        startStateCommand(wantedState);
    }

    /**
     * Tells the state machine that the robot is in the given state, without running anything.
     * Cancels the running state command and state end conditions, and doesn't start new ones.
     * Use it when the next thing to happen is a transition from that state.
     *
     * @param state The state to assume.
     */
    public void assumeState(StateEnum state) {
        currentPath = null;
        targetState = null;
        cancelStateEnds();
        stateCommand.stop();

        NinjasLogger.logEvent("[" + getName() + "] Assume state " + state.name());
        currentState = state;
    }

    /**
     * Go to a state through the shortest path of edges (BFS), starting the next transition each time a state is
     * reached. Every state on the way runs its state command.
     * <p>
     * Does nothing if the machine is transitioning or there is no path. Don't call it with the current state:
     * that throws {@link UnsupportedOperationException}.
     *
     * @param wantedState The final state of the path.
     */
    public void runStatesPath(StateEnum wantedState) {
        GraphPath<StateEnum, DefaultEdge> path = bfs.getPath(getCurrentState(), wantedState);
        if (path == null || isTransitioning())
            return;

        currentPath = path.getVertexList();
        currentPath.remove(0);
        if (currentPath.isEmpty()) {
            currentPath = null;
            return;
        }

        changeState(currentPath.get(0), false, true);

        currentPath.remove(0);
        if (currentPath.isEmpty())
            currentPath = null;
    }

    /**
     * @param wantedState The state to change to.
     * @return An instant command that runs {@link #changeState(Enum)}. It doesn't wait for the state to be reached.
     */
    public Command changeStateCommand(StateEnum wantedState) {
        return Commands.runOnce(() -> changeState(wantedState));
    }

    /**
     * @param wantedState The state to change to.
     * @return An instant command that runs {@link #changeStateForce(Enum)}.
     */
    public Command changeStateForceCommand(StateEnum wantedState) {
        return Commands.runOnce(() -> changeStateForce(wantedState));
    }

    /**
     * @param wantedState The state to force into.
     * @return An instant command that runs {@link #forceState(Enum)}.
     */
    public Command forceStateCommand(StateEnum wantedState) {
        return Commands.runOnce(() -> forceState(wantedState));
    }

    /**
     * @param start The start state
     * @param end The end state
     * @return Whether there is an edge connecting the start state to the end state.
     */
    public boolean canTransitionTo(StateEnum start, StateEnum end) {
        return graph.containsEdge(start, end);
    }

    /**
     * @param state The state
     * @return Whether the robot can transition to this state: Whether there is an edge connecting the current robot state to this state.
     */
    public boolean canTransitionTo(StateEnum state) {
        return graph.containsEdge(getCurrentState(), state);
    }

    /**
     * @return Whether the robot is currently transitioning from one state to another: the target state wasn't reached yet.
     */
    public boolean isTransitioning() {
        return targetState != null;
    }

    /**
     * @return The state the machine is in. While transitioning this is still the state it left, see
     *     {@link #getTargetState()}.
     */
    public StateEnum getCurrentState() {
        return currentState;
    }

    /**
     * @return The state the statemachine is currently transitioning to, or null if not transitioning.
     */
    public StateEnum getTargetState() {
        return targetState;
    }

    /**
     * @param states One or more states to check against.
     * @return Whether the current state is one of the given states.
     */
    public boolean isInStates(StateEnum... states) {
        return Arrays.asList(states).contains(getCurrentState());
    }

    /**
     * @return Whether the state machine is currently following a path started by {@link #runStatesPath(Enum)}.
     */
    public boolean isRunningPath() {
        return currentPath != null;
    }

    /**
     * @return The final target state of the current BFS path, or null if no path is running.
     */
    public StateEnum getPathTarget() {
        if (currentPath != null)
            return currentPath.get(currentPath.size() - 1);
        return null;
    }

    /**
     * @return The remaining states in the current BFS path (excluding the current state), or null if no path is running.
     */
    public List<StateEnum> getCurrentPath() {
        return currentPath;
    }

    /**
     * Allow a transition from the start state to the end state.
     * @param start The state to transition from.
     * @param end The state to transition to.
     */
    public void addEdge(StateEnum start, StateEnum end) {
        if (start.equals(end)) {
            NinjasLogger.logEvent("[" + getName() + "] Start and end state of an edge cannot be the same");
            return;
        }
        graph.addEdge(start, end);
    }

    /**
     * Add edges from all start states to all end states.
     * @param start The list of start states.
     * @param end The list of end states.
     */
    public void addEdge(List<StateEnum> start, List<StateEnum> end) {
        for(StateEnum startState : start) {
            for(StateEnum endState : end) {
                if(startState != endState) {
                    addEdge(startState, endState);
                }
            }
        }
    }

    /**
     * Add edges from all start states to the end state.
     * @param start The list of start states.
     * @param end The end state.
     */
    public void addEdge(List<StateEnum> start, StateEnum end) {
        addEdge(start, List.of(end));
    }

    /**
     * Add edges from start state to all end states.
     * @param start The start state.
     * @param end The list of end states.
     */
    public void addEdge(StateEnum start, List<StateEnum> end) {
        addEdge(List.of(start), end);
    }

    /**
     * Allow transitions in both directions between two states.
     * @param first One state.
     * @param second The other state.
     */
    public void addBiEdge(StateEnum first, StateEnum second) {
        addEdge(first, second);
        addEdge(second, first);
    }

    /**
     * Allow transitions in both directions between every first state and every second state.
     * States inside the same list are not connected to each other.
     * @param first The first list of states.
     * @param second The second list of states.
     */
    public void addBiEdge(List<StateEnum> first, List<StateEnum> second) {
        addEdge(first, second);
        addEdge(second, first);
    }

    /**
     * Allow transitions in both directions between each of the first states and the second state.
     * @param first The list of states.
     * @param second The state.
     */
    public void addBiEdge(List<StateEnum> first, StateEnum second) {
        addEdge(first, second);
        addEdge(second, first);
    }

    /**
     * Allow transitions in both directions between the first state and each of the second states.
     * @param first The state.
     * @param second The list of states.
     */
    public void addBiEdge(StateEnum first, List<StateEnum> second) {
        addEdge(first, second);
        addEdge(second, first);
    }

    /**
     * Add edges from all states to the end state.
     * @param end The end state.
     */
    public void addOmniEdge(StateEnum end) {
        for(StateEnum state : stateEnumClass.getEnumConstants()) {
            if(state != end) {
                addEdge(state, end);
            }
        }
    }

    /**
     * Add an end condition for a state.
     * When the command finishes running, the statemachine will transition from the state to the wanted state.
     * The command MUST NOT convey actual logic, but should only be for waiting for some event.
     * For example, any waitUntil or waitTime commands are accepted.
     * @param subsystem The subsystem this belongs to.
     * @param state The state this end condition applies to.
     * @param waitCommand A command which represents an end condition which when finishes will transition to the state.
     * @param nextState The state to transition to when command finishes.
     */
    public void addStateEnd(SubsystemBase subsystem, StateEnum state, StateEndCommand waitCommand, StateEnum nextState) {
        addStateEnd(subsystem, state, (Command) waitCommand, nextState);
    }

    private void addStateEnd(SubsystemBase subsystem, StateEnum state, Command waitCommand, StateEnum nextState) {
        statesOf(subsystem);
        stateEnds.get(state).put(waitCommand, nextState);
        stateEndOwners.put(waitCommand, subsystem);
    }

    /**
     * Add an end condition for a state.
     * When the condition is true, the statemachine will transition from the state to the wanted state.
     * @param subsystem The subsystem this belongs to.
     * @param state The state this end condition applies to.
     * @param condition An end condition which when equals true will transition to the state.
     * @param nextState The state to transition to when command finishes.
     */
    public void addStateEnd(SubsystemBase subsystem, StateEnum state, BooleanSupplier condition, StateEnum nextState) {
        addStateEnd(subsystem, state, Commands.waitUntil(condition), nextState);
    }


    /**
     * Add an end condition for a state.
     * When enough time passed since transitioning to this start, the statemachine will transition from the state to the wanted state.
     * @param subsystem The subsystem this belongs to.
     * @param state The state this end condition applies to.
     * @param time Amount of time to wait before transition.
     * @param nextState The state to transition to when command finishes.
     */
    public void addStateEnd(SubsystemBase subsystem, StateEnum state, Time time, StateEnum nextState) {
        addStateEnd(subsystem, state, Commands.waitTime(time), nextState);
    }

    /**
     * Set the command of a state: everything the hardware should do to get to the state and stay in it.
     * The command starts when a transition to the state starts, and is cancelled when a transition to another state starts.
     * If the command finished early it will NOT be run again in a loop.
     * Calling it again for the same state adds another command that runs in parallel.
     * @param subsystem The subsystem this belongs to.
     * @param state The state to set its command
     * @param command The command of the state
     */
    public void addStateCommand(SubsystemBase subsystem, StateEnum state, Command command) {
        statesOf(subsystem).add(state);
        stateCommands.merge(state, command, (first, second) -> Commands.parallel(first, second));
    }

    /**
     * Set how to know the hardware reached a state. Until the condition is true the machine is still transitioning.
     * Compare measured values to this state's own targets, not to whatever goal the controller currently has.
     * Calling it again for the same state adds a condition: all of them have to be true.
     * @param subsystem The subsystem this belongs to.
     * @param state The state.
     * @param condition True when the hardware is at the state.
     */
    public void addAtState(SubsystemBase subsystem, StateEnum state, BooleanSupplier condition) {
        statesOf(subsystem);
        atStateConditions.computeIfAbsent(state, key -> new LinkedHashMap<>()).merge(subsystem, condition,
            (first, second) -> () -> first.getAsBoolean() && second.getAsBoolean());
    }

    /**
     * Set a state command that is an action with an end (for example: pump 3 times).
     * The state counts as reached only when the command finishes.
     * @param subsystem The subsystem this belongs to.
     * @param state The state.
     * @param command The command of the state, must finish by itself.
     */
    public void addStateAction(SubsystemBase subsystem, StateEnum state, Command command) {
        boolean[] done = { false };
        addStateCommand(subsystem, state, Commands.sequence(
            Commands.runOnce(() -> done[0] = false),
            command,
            Commands.runOnce(() -> done[0] = true)
        ));
        addAtState(subsystem, state, () -> done[0]);
    }

    /**
     * Prints the states and edges to the console, and the states each subsystem has no command for.
     * Call it after all the subsystems were created.
     */
    public void printGraph() {
        System.out.println("---------------" + getName() + " Graph---------------");
        for (StateEnum vertex : graph.vertexSet()) {
            System.out.println("State: " + vertex);

            var outgoingEdges = graph.outgoingEdgesOf(vertex);
            if (outgoingEdges.isEmpty()) {
                System.out.println("  (no outgoing edges)");
            } else {
                for (DefaultEdge edge : outgoingEdges) {
                    StateEnum target = graph.getEdgeTarget(edge);
                    System.out.println("  -> " + target);
                }
            }
            System.out.println();
        }
        for (SubsystemBase subsystem : subsystems.keySet()) {
            Set<StateEnum> missing = statesWithoutCommand(subsystem);
            if (!missing.isEmpty())
                System.out.println(subsystem.getName() + " has no state command for " + missing);
        }
        System.out.println("---------------" + getName() + " Graph---------------");
    }
}
