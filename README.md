# NinjasLib `one-graph-2026`: the graph state machine

This branch is NinjasLib for **WPILib 2026** (package `frc.lib.NinjasLib`) where all the robot logic lives in the
states of one graph. It needs WPILib command-based, AdvantageKit and JGraphT.
For WPILib 2027 use the branch `one-graph-2027`.

NinjasLib's state machine is a **directed graph of states**. An enum lists the states, edges say which
state may follow which, and each state says what the hardware does in it.

| Class | What it is |
|---|---|
| `StateMachineBase<S>` | The state machine: the graph, the states' logic and the transitions. A `SubsystemBase`. |
| `StateSubsystem<S>` | Interface for a subsystem that adds its own logic to a shared machine. |
| `StateEndCommand` | A sequence of waits, used as the condition for leaving a state. |
| `BackgroundCommand` | The slot the machine uses to run the current state command. |

## The idea: logic in states, not in edges

An **edge carries no commands**. It only means "this transition is allowed". Everything the robot does is
attached to a state:

| A state can have | Added with | Meaning |
|---|---|---|
| State command | `addStateCommand` | What the hardware does to get to the state and stay in it |
| At-state condition | `addAtState` | How to know the hardware got there |
| State end | `addStateEnd` | When to leave the state by itself, and to where |

You write each behavior once per state, instead of once per edge. Adding a new way into a state is one
`addEdge` line.

```mermaid
stateDiagram-v2
    [*] --> UNKNOWN
    UNKNOWN --> IDLE
    IDLE --> INTAKE
    INTAKE --> IDLE: has piece
    IDLE --> PREPARE
    PREPARE --> SHOOT: at speed
    SHOOT --> IDLE: after 1 s
```

## How a transition works

`changeState(B)` while in `A`:

1. The machine checks there is an edge `A -> B`. If not, nothing happens.
2. `A`'s state ends and state command are cancelled.
3. `B`'s state command starts. `getTargetState()` is now `B`, `getCurrentState()` is still `A`.
4. Each loop the machine checks `B`'s at-state condition. The first loop is skipped, so the command and the
   sensors have time to update. A state without a condition is reached on the next loop.
5. `B` is reached: it becomes the current state and its state ends start. Its command **keeps running**.

A transition that takes more than 5 seconds reports a Driver Station warning. It keeps waiting.

## Defining a state machine

### One machine, several subsystems

This is the recommended shape when states describe the whole robot. The **edges are in one place**, and
**each subsystem says what it does** in every state.

```java
public enum RobotStates { UNKNOWN, IDLE, INTAKE, PREPARE, SHOOT }
```

```java
public class Shooter extends SubsystemBase implements StateSubsystem<RobotStates> {
    @Override
    public void defineStates(StateMachineBase<RobotStates> machine) {
        machine.addStateCommand(IDLE, stopCmd());
        machine.addStateCommand(INTAKE, stopCmd());
        machine.addStateCommand(PREPARE, spinUpCmd());
        machine.addStateCommand(SHOOT, spinUpCmd());

        machine.addStateEnd(PREPARE, this::atSpeed, SHOOT);
        machine.addStateEnd(SHOOT, Seconds.of(1), IDLE);
    }
}
```

```java
public class RobotContainer {
    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();
    private final StateMachineBase<RobotStates> machine =
        new StateMachineBase<>(RobotStates.class);

    public RobotContainer() {
        machine.setName("Robot"); // part of the log keys

        machine.addEdge(UNKNOWN, IDLE);
        machine.addEdge(IDLE, INTAKE);
        machine.addEdge(INTAKE, IDLE);
        machine.addEdge(IDLE, PREPARE);
        machine.addEdge(PREPARE, SHOOT);
        machine.addEdge(SHOOT, IDLE);

        List.<StateSubsystem<RobotStates>>of(intake, shooter)
            .forEach(subsystem -> subsystem.defineStates(machine));

        machine.printGraph();
    }
}
```

When several subsystems use the same state:

- their **state commands run in parallel**,
- **all** their at-state conditions must be true before the state is reached,
- each of their state ends is checked.

### One subsystem, its own machine

Extend the class and override `define()`:

```java
public class Indexer extends StateMachineBase<Indexer.State> {
    public enum State { UNKNOWN, IDLE, FEEDING }

    public Indexer() {
        super(State.class);
    }

    @Override
    protected void define() {
        addEdge(State.UNKNOWN, State.IDLE);
        addEdge(State.IDLE, State.FEEDING);
        addEdge(State.FEEDING, State.IDLE);

        addStateCommand(State.IDLE, Commands.runOnce(() -> setPercent(0)));
        addStateCommand(State.FEEDING, Commands.runOnce(() -> setPercent(1)));
        addStateEnd(State.FEEDING, () -> !hasPiece(), State.IDLE);
    }

    @Override
    public void periodic() {
        // read your sensors first
        super.periodic();
    }
}
```

> **`define()` runs inside the base constructor.** Your class's fields are not set yet when `define()` runs. Don't read them there directly (inside a
> lambda that runs later is fine), and create anything `define()` needs before the machine.

## Function reference

### Creating

| Function | What it does |
|---|---|
| `StateMachineBase(states)` | Creates the graph with every enum value as a state, then calls `define()`. The first enum value is the starting state. It is only a label: nothing runs for it until it is entered. |
| `createShared(states)` | Static. Creates the one shared machine of the robot. A second call throws. |
| `getShared(states)` | Static. Returns the shared machine. Throws if it wasn't created, or was created with another enum. |
| `define()` | Override to build the graph. Does nothing by default. |
| `defineStates(machine)` | `StateSubsystem`'s single method: add the subsystem's commands, conditions and ends. |
| `printGraph()` | Prints every state and its edges. Runs by itself after `define()` if it added edges. |

### Edges

| Function | What it does |
|---|---|
| `addEdge(start, end)` | Allows one transition. An edge from a state to itself is ignored. |
| `addEdge(List starts, end)` | From each of the states to one state. |
| `addEdge(start, List ends)` | From one state to each of the states. |
| `addEdge(List starts, List ends)` | Every start to every end. |
| `addOmniEdge(end)` | From every other state to `end`. |
| `addBiEdge(first, second)` | Both directions between the two. Each side can be a state or a `List`; states in one list are not connected to each other. |

### State logic

| Function | What it does |
|---|---|
| `addStateCommand(state, command)` | Starts when a transition to the state starts, cancelled when a transition to another state starts. Runs once, it is not repeated if it finishes. Calling again adds a parallel command. |
| `addAtState(state, condition)` | The state is reached only when the condition is true. Calling again adds a condition, and all must be true. |
| `addStateAction(state, command)` | A command with an end (pump 3 times). The state is reached when it finishes. |
| `addStateEnd(state, BooleanSupplier, next)` | Leave to `next` when the condition is true. |
| `addStateEnd(state, Time, next)` | Leave to `next` after this long in the state, counted from when it was reached. |
| `addStateEnd(state, StateEndCommand, next)` | Leave to `next` when a sequence of waits finishes. |

State ends are checked only after the state was reached, and only work if there is an edge `state -> next`.
If two ends of one state are true in the same loop, which one wins is not defined.

### Driving the machine

| Function | What it does |
|---|---|
| `changeState(state)` | Follows the edge from the current state. Ignored while transitioning. |
| `changeStateForce(state)` | Also works while transitioning: follows the edge from the **target** state. |
| `runStatesPath(state)` | Goes through the shortest path, one state at a time. Ignored while transitioning. Passing the current state does nothing. |
| `forceState(state)` | Jumps there ignoring the graph, and **runs its state command**. No at-state check. |
| `assumeState(state)` | Only sets where the robot is. Cancels the running command and ends, runs nothing. |
| `changeStateCommand(state)` | `changeState` as an instant command, for triggers. |
| `changeStateForceCommand(state)` | `changeStateForce` as an instant command. |
| `forceStateCommand(state)` | `forceState` as an instant command. |

The instant commands finish immediately. To wait for a state, add
`Commands.waitUntil(() -> machine.isInStates(SHOOT))`.

### Reading the state

| Function | Returns |
|---|---|
| `getCurrentState()` | The state the robot is in. While transitioning, the state it left. |
| `getTargetState()` | Where it is going, or `null`. |
| `isTransitioning()` | Whether the target wasn't reached yet. |
| `isInStates(states...)` | Whether the current state is one of these. |
| `canTransitionTo(state)` | Whether there is an edge from the current state. |
| `canTransitionTo(start, end)` | Whether there is an edge between the two. |
| `isRunningPath()` | Whether a path has more steps waiting. |
| `getPathTarget()` | The last state of the path, or `null`. |
| `getCurrentPath()` | The steps still waiting, or `null`. |
| `periodic()` | Checks ends and arrival, and logs. Runs by itself; if you override it, call `super.periodic()`. |

Log keys are `<name>/State Machine/...`: `Is Transitioning`, `Current State`, `Target State`
and `Path States`.

## Paths: `runStatesPath`

`runStatesPath(state)` reaches a state that has no direct edge. It takes the path with the **fewest edges**
and goes through it one state at a time.

```java
// INTAKE -> IDLE -> PREPARE
machine.runStatesPath(PREPARE);
```

- Every state on the way starts its state command, and its at-state condition is waited for.
- **State ends of the states in between don't fire.** A wait in the middle of a path must be an `addAtState`.
- It does nothing while transitioning, when there is no path, or when the target is the current state.
- Any `changeState` call cancels the rest of the path, even one that is ignored because of a transition.
  So do `changeStateForce`, `forceState` and `assumeState`.
- `isRunningPath()` is true only while steps are still waiting to start.
- Use it only when every possible path to the target is safe.

## Best practices

**Design the graph for safety.** An edge is a promise that going directly from one state to the other can't
break the robot. If it can, don't add the edge: add a state in the middle.

**Say what every subsystem does in every state.** A state command is cancelled when you leave, but a motor
that was told to run keeps running. A state that needs it stopped must say so. A `switch` over the enum with
no `default` makes the compiler check that you handled every state:

```java
private Command commandFor(RobotStates state) {
    return switch (state) {
        case UNKNOWN -> Commands.none();
        case IDLE, INTAKE -> stopCmd();
        case PREPARE, SHOOT -> spinUpCmd();
    };
}

for (RobotStates state : RobotStates.values())
    machine.addStateCommand(state, commandFor(state));
```

**Create a new command on every call.** Write `stopCmd()` as a method that returns a new command. A command
object that was composed with another can't be scheduled alone somewhere else.

**Commands of one state must not share requirements.** They run in one parallel group, which WPILib refuses
to build if two of them require the same subsystem.

**Make state commands safe to restart.** Two states with the same behavior still cancel and start it again.
Reset counters and timers when the command starts.

**Compare measurements to this state's own target.** Right after a transition a controller's "at goal" may
still refer to the previous goal.

```java
machine.addAtState(CLOSED, () -> Math.abs(getPosition() - kClosed) < kTolerance);
```

**Only wait in state ends.** A state end decides *when to leave*. Moving hardware belongs in the state command.

**Don't use a condition that can stay false.** A jammed mechanism leaves the machine transitioning, and
`changeState` is ignored meanwhile. Use `changeStateForce` for buttons that must always work, and give such
states an edge out.

**Start from `UNKNOWN`.** At the start of a mode call `assumeState(UNKNOWN)`, then `changeStateForce` to the
first real state.

**Don't change states while disabled.** WPILib does not schedule normal commands while disabled, so the
state would change without its command running.

**Keep button logic in one place.** Put methods such as `shoot()` or `stopShooting()` next to the edges, and
let triggers call them.

## Troubleshooting

| Problem | Usual reason |
|---|---|
| `changeState` does nothing | No edge from the current state, or the machine is still transitioning |
| Stuck transitioning, warning after 5 s | An at-state condition never becomes true |
| A state end never fires | No edge to its next state, or the state wasn't reached yet |
| The starting state does nothing | Its command only runs after the state is entered |
| `IllegalArgumentException` about requirements | Two commands of one state require the same subsystem |
| A motor keeps running in the next state | That state's command doesn't stop it |

## Moving from edge commands

| Before | Now |
|---|---|
| `addEdge(A, B, command)` | `addEdge(A, B)` and `addStateCommand(B, command)` |
| `addOmniEdge(B, () -> command)` | `addOmniEdge(B)` and `addStateCommand(B, command)` |
| An edge command ending with `waitUntil(...)` | `addAtState(B, ...)` |
| An edge command that must finish | `addStateAction(B, command)` |
| `getCurrentEdgeCommand()` | Removed. Use `isTransitioning()` and `getTargetState()`. |
