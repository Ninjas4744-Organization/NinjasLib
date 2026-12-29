# NinjasLib `one-graph-2026`: the graph state machine

This branch is NinjasLib for **WPILib 2026** (package `frc.lib.NinjasLib`) where all the robot logic lives in the
states of one graph. It needs WPILib command-based, AdvantageKit and JGraphT.
For WPILib 2027 use the branch `one-graph-2027`.

NinjasLib's state machine is a **directed graph of states**. An enum lists the states, edges say which
state may follow which, and each state says what the hardware does in it.

| Class | What it is |
|---|---|
| `StateMachine` | The state machine of the robot, used through static methods like `CommandScheduler`. Nothing to create. |
| `StateSubsystem<S>` | Base class of a subsystem that says what it does in the states. Extend it instead of `SubsystemBase`. |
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

## Architecture

There is **one state machine** for the whole robot. Three places talk to it, and each has one job:

```mermaid
flowchart TD
    States["<b>States</b><br/>enum: the states of the whole robot"]
    RC["<b>RobotContainer</b><br/>defineEdges()"]
    TR["<b>Triggers, autonomous</b>"]
    subgraph SUB["Subsystems: each extends StateSubsystem&lt;States&gt;"]
        S1["<b>IntakeRail</b>"]
        S2["<b>Shooter</b>"]
        S3["<b>Indexer, ...</b>"]
    end
    SM["<b>StateMachine</b><br/>static methods, the only entry point"]
    B["<b>StateMachineBase</b><br/>the one instance: graph, conditions, transitions"]
    BG["<b>BackgroundCommand</b><br/>runs the commands of the current state"]
    HW["<b>Motors and sensors</b>"]

    States -.->|names the states| SM
    RC -->|edges| SM
    TR -->|changeState| SM
    SUB -->|state commands, at-states, state ends| SM
    SM --> B
    B --> BG
    BG -->|all subsystems in parallel| HW
```

| Part | Its job | What it must not do |
|---|---|---|
| `States` | Lists the states of the whole robot | |
| `RobotContainer` | Defines the edges: which state may follow which | Say what a subsystem does |
| Each subsystem | Says what **it** does in each state, and how to know it got there | Define edges |
| Triggers, autonomous | Ask for a state | Move hardware directly |
| `StateMachine` | Passes every call to the one `StateMachineBase` | |
| `StateMachineBase` | Holds the graph and runs the transitions. Internal to the library. | |

### Who does what

`StateSubsystem` adds everything under the subsystem that called it, so the machine knows which subsystem each
command, condition and end belongs to:

- **Stuck transitions name the subsystem:** `Still not at RESET after 5.0 seconds: waiting for IntakeRail`.
- **State ends name who caused them:** `State end condition HUB -> UNJAM_HUB (Accelerator)`.
- **`printGraph()` lists the states a subsystem has no command for.** Sometimes that is on purpose.
- **The log has the at-state of each subsystem** in `At State/<subsystem>`, and `Waiting For`.

The state is still shared: the robot reaches it only when **every** subsystem did.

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

The **edges are in one place**, and **each subsystem says in its constructor what it does** in every state.

```java
public enum States { UNKNOWN, IDLE, INTAKE, PREPARE, SHOOT }
```

```java
public class Shooter extends StateSubsystem<States> {
    public Shooter() {
        addStateCommand(IDLE, stopCmd());
        addStateCommand(INTAKE, stopCmd());
        addStateCommand(PREPARE, spinUpCmd());
        addStateCommand(SHOOT, spinUpCmd());

        addAtState(PREPARE, this::atSpeed);

        addStateEnd(PREPARE, () -> true, SHOOT); // as soon as PREPARE is reached
        addStateEnd(SHOOT, Seconds.of(1), IDLE);
    }
}
```

```java
public class RobotContainer {
    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();

    public RobotContainer() {
        defineEdges();
        StateMachine.printGraph();
    }

    private static void defineEdges() {
        StateMachine.addEdge(UNKNOWN, IDLE);
        StateMachine.addBiEdge(IDLE, INTAKE);
        StateMachine.addEdge(IDLE, PREPARE);
        StateMachine.addEdge(PREPARE, SHOOT);
        StateMachine.addEdge(SHOOT, IDLE);
    }
}
```

```java
// anywhere, for example in the triggers
controller.R1().onTrue(StateMachine.changeStateCommand(INTAKE));
```

When several subsystems use the same state:

- their **state commands run in parallel**,
- **all** their at-state conditions must be true before the state is reached,
- each of their state ends is checked.

## Function reference

### Creating

| Function | What it does |
|---|---|
| `extends StateSubsystem<States>` | Gives the subsystem `addStateCommand`, `addAtState`, `addStateAction` and `addStateEnd`. |
| `printGraph()` | Prints every state and its edges, and the states each subsystem has no command for. Call it after all the subsystems were created. |

The machine is created by the first call that names a state, and starts in the first value of the enum. Every
enum value is a state, and two enums can't be used. Methods that don't name a state, such as
`getCurrentState()`, throw if the machine wasn't created yet.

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

Inside a subsystem call them directly. From outside, pass the subsystem first:
`StateMachine.addAtState(subsystem, state, condition)`.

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
`Commands.waitUntil(() -> StateMachine.isInStates(SHOOT))`.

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

Log keys are `Robot/State Machine/...`: `Is Transitioning`, `Current State`, `Target State`,
`Path States`, `Waiting For` and `At State/<subsystem>`.

## Paths: `runStatesPath`

`runStatesPath(state)` reaches a state that has no direct edge. It takes the path with the **fewest edges**
and goes through it one state at a time.

```java
// INTAKE -> IDLE -> PREPARE
StateMachine.runStatesPath(PREPARE);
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
private Command commandFor(States state) {
    return switch (state) {
        case UNKNOWN -> Commands.none();
        case IDLE, INTAKE -> stopCmd();
        case PREPARE, SHOOT -> spinUpCmd();
    };
}

for (States state : States.values())
    addStateCommand(state, commandFor(state));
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
addAtState(CLOSED, () -> Math.abs(getPosition() - kClosed) < kTolerance);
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
| Stuck transitioning, warning after 5 s | An at-state condition never becomes true. The warning names the subsystem |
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
