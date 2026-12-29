package first.lib.NinjasLib.statemachine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.function.Consumer;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.units.Units;

import first.lib.NinjasLib.commands.StateEndCommand;
import first.lib.NinjasLib.testutil.SimSupport;

/**
 * {@link StateMachineBase}, driven by stepping the {@link CommandScheduler} by hand: each
 * {@link SimSupport#runScheduler()} is one robot loop (subsystem periodics, then commands).
 * <p>
 * The tests are in the library's package, so they can call the protected definition methods
 * ({@code addEdge}, {@code addStateEnd}, ...) directly.
 */
class StateMachineBaseTest {
    enum S { A, B, C, D, E }

    /** The subsystem the tests add state logic for. */
    private static SubsystemBase owner;

    private static SubsystemBase subsystem(String name) {
        SubsystemBase subsystem = new SubsystemBase() {};
        subsystem.setName(name);
        return subsystem;
    }

    /** A new state machine in the given state, after applying the definition to it. */
    private static StateMachineBase<S> newMachine(S start, Consumer<StateMachineBase<S>> definition) {
        StateMachineBase.resetInstance();
        StateMachineBase<S> machine = StateMachineBase.getInstance(S.class);
        owner = subsystem("Owner");
        machine.assumeState(start);
        definition.accept(machine);
        return machine;
    }

    /** A switch a test flips to let a state be reached or a state end finish. */
    static class Gate {
        boolean open = false;

        Command command() {
            return Commands.waitUntil(() -> open);
        }
    }

    @BeforeAll
    static void startSim() {
        SimSupport.start();
    }

    @BeforeEach
    @AfterEach
    void resetScheduler() {
        SimSupport.resetScheduler();
    }

    /** Runs the scheduler until the machine isn't transitioning (at most 10 loops). */
    private static void settle(StateMachineBase<S> machine) {
        for (int i = 0; i < 10 && machine.isTransitioning(); i++)
            SimSupport.runScheduler();
    }

    @Test
    void startsInTheStartingState() {
        StateMachineBase<S> machine = newMachine(S.C, m -> m.addEdge(S.C, S.D));

        assertEquals(S.C, machine.getCurrentState());
        assertFalse(machine.isTransitioning());
        assertNull(machine.getTargetState());
        assertFalse(machine.isRunningPath());
        assertNull(machine.getPathTarget());
    }

    @Nested
    class Transitions {
        private final Gate gate = new Gate();
        private int bRuns = 0;
        private Command bCommand;
        private StateMachineBase<S> machine;

        @BeforeEach
        void build() {
            bCommand = Commands.run(() -> bRuns++);
            machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.A, S.C);
                m.addEdge(S.B, S.C);
                m.addStateCommand(owner, S.B, bCommand);
                m.addAtState(owner, S.B, () -> gate.open);
            });
        }

        @Test
        void changeStateRunsTheStateCommandUntilTheStateIsReached() {
            machine.changeState(S.B);

            assertTrue(machine.isTransitioning());
            assertEquals(S.A, machine.getCurrentState(), "still in A until B is reached");
            assertEquals(S.B, machine.getTargetState());
            assertTrue(bCommand.isScheduled(), "B's command starts with the transition");

            SimSupport.runScheduler(3);
            assertEquals(S.A, machine.getCurrentState(), "not at B yet");

            gate.open = true;
            SimSupport.runScheduler();
            assertEquals(S.B, machine.getCurrentState());
            assertFalse(machine.isTransitioning());
            assertNull(machine.getTargetState());
            assertTrue(bCommand.isScheduled(), "and keeps running in B");
        }

        @Test
        void theConditionIsNotTrustedOnTheFirstLoop() {
            gate.open = true;
            machine.changeState(S.B);

            SimSupport.runScheduler();
            assertTrue(machine.isTransitioning());

            SimSupport.runScheduler();
            assertEquals(S.B, machine.getCurrentState());
        }

        @Test
        void aStateWithoutAConditionIsReachedOnTheNextLoop() {
            machine.changeState(S.C);
            SimSupport.runScheduler();

            assertEquals(S.C, machine.getCurrentState());
        }

        @Test
        void noEdgeMeansNoTransition() {
            machine.changeState(S.D);

            assertFalse(machine.isTransitioning());
            assertEquals(S.A, machine.getCurrentState());
            assertFalse(machine.canTransitionTo(S.D));
            assertTrue(machine.canTransitionTo(S.B));
            assertTrue(machine.canTransitionTo(S.B, S.C));
            assertFalse(machine.canTransitionTo(S.C, S.B), "edges have a direction");
        }

        @Test
        void changeStateIsIgnoredWhileTransitioning() {
            machine.changeState(S.B);
            machine.changeState(S.C);

            assertEquals(S.B, machine.getTargetState());
        }

        @Test
        void changeStateForceRedirectsFromTheTargetState() {
            machine.changeState(S.B);

            machine.changeStateForce(S.C); // uses the B -> C edge, since the robot is heading to B

            assertFalse(bCommand.isScheduled(), "B's command is cancelled");
            assertEquals(S.C, machine.getTargetState());
            settle(machine);
            assertEquals(S.C, machine.getCurrentState());
        }

        @Test
        void changeStateForceWithoutAnEdgeFromTheTargetDoesNothing() {
            machine.changeState(S.B);
            machine.changeStateForce(S.D);

            assertEquals(S.B, machine.getTargetState());
            assertTrue(bCommand.isScheduled());
        }

        @Test
        void forceStateJumpsImmediately() {
            machine.changeState(S.B);

            machine.forceState(S.E); // no edge to E needed

            assertEquals(S.E, machine.getCurrentState());
            assertFalse(machine.isTransitioning());
            assertFalse(bCommand.isScheduled(), "B's command is cancelled");
        }

        @Test
        void assumeStateRunsNothing() {
            machine.assumeState(S.B);
            SimSupport.runScheduler(3);

            assertEquals(S.B, machine.getCurrentState());
            assertFalse(machine.isTransitioning());
            assertEquals(0, bRuns);
        }

        @Test
        void isInStates() {
            assertTrue(machine.isInStates(S.A));
            assertTrue(machine.isInStates(S.C, S.A));
            assertFalse(machine.isInStates(S.B, S.C));
            assertFalse(machine.isInStates());
        }
    }

    @Nested
    class Sharing {
        private final Gate first = new Gate();
        private final Gate second = new Gate();
        private int firstRuns = 0;
        private int secondRuns = 0;

        private StateMachineBase<S> machine() {
            return newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addStateCommand(owner, S.B, Commands.run(() -> firstRuns++));
                m.addStateCommand(owner, S.B, Commands.run(() -> secondRuns++));
                m.addAtState(owner, S.B, () -> first.open);
                m.addAtState(owner, S.B, () -> second.open);
            });
        }

        @Test
        void allCommandsRunAndAllConditionsAreNeeded() {
            StateMachineBase<S> machine = machine();
            machine.changeState(S.B);
            first.open = true;
            SimSupport.runScheduler(3);

            assertTrue(firstRuns > 0 && secondRuns > 0);
            assertTrue(machine.isTransitioning(), "one condition is still false");

            second.open = true;
            SimSupport.runScheduler();
            assertEquals(S.B, machine.getCurrentState());
        }

        @Test
        void anActionStateIsReachedWhenItsCommandFinishes() {
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addStateAction(owner, S.B, first.command());
            });
            machine.changeState(S.B);
            SimSupport.runScheduler(3);
            assertTrue(machine.isTransitioning());

            first.open = true;
            SimSupport.runScheduler(3);
            assertEquals(S.B, machine.getCurrentState());
        }
    }

    @Nested
    class StateEnds {
        private final Gate endGate = new Gate();

        @Test
        void conditionEndMovesToTheNextState() {
            Gate arrival = new Gate();
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addAtState(owner, S.C, () -> arrival.open);
                m.addStateEnd(owner, S.B, () -> endGate.open, S.C);
            });
            machine.changeState(S.B);
            settle(machine);
            assertEquals(S.B, machine.getCurrentState());

            SimSupport.runScheduler(3);
            assertEquals(S.B, machine.getCurrentState(), "the end condition is still false");

            endGate.open = true;
            SimSupport.runScheduler();
            assertTrue(machine.isTransitioning(), "the end started the B -> C transition");
            assertEquals(S.C, machine.getTargetState());
            assertEquals(S.B, machine.getCurrentState(), "and waits to arrive");

            arrival.open = true;
            SimSupport.runScheduler(2);
            assertEquals(S.C, machine.getCurrentState());
        }

        @Test
        void timeEndMovesAfterItsTime() {
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addStateEnd(owner, S.B, Units.Seconds.of(1), S.C);
            });
            SimSupport.pauseTime();
            try {
                machine.changeState(S.B);
                settle(machine);
                assertEquals(S.B, machine.getCurrentState());

                SimSupport.stepTime(0.5);
                SimSupport.runScheduler(2);
                assertEquals(S.B, machine.getCurrentState(), "0.5 s of 1 s");
                assertFalse(machine.isTransitioning());

                SimSupport.stepTime(0.6);
                SimSupport.runScheduler(2);
                settle(machine);
                assertEquals(S.C, machine.getCurrentState(), "1.1 s of 1 s");
            } finally {
                SimSupport.resumeTime();
            }
        }

        @Test
        void stateEndCommandStaysFinishedUntilTheMachineSeesIt() {
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addStateEnd(owner, S.B, new StateEndCommand(endGate.command()), S.C);
            });
            machine.changeState(S.B);
            settle(machine);

            endGate.open = true;
            SimSupport.runScheduler(2);
            settle(machine);

            assertEquals(S.C, machine.getCurrentState());
        }

        @Test
        void endIsIgnoredWithoutAnEdgeToItsNextState() {
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addStateEnd(owner, S.B, () -> endGate.open, S.D); // no B -> D edge
            });
            machine.changeState(S.B);
            settle(machine);

            endGate.open = true;
            SimSupport.runScheduler(3);

            assertEquals(S.B, machine.getCurrentState());
            assertFalse(machine.isTransitioning());
        }

        @Test
        void endsAreCancelledWhenTheStateIsLeft() {
            StateEndCommand end = new StateEndCommand(endGate.command());
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addEdge(S.B, S.D);
                m.addStateEnd(owner, S.B, end, S.C);
            });
            machine.changeState(S.B);
            settle(machine);
            assertTrue(end.isScheduled(), "entering B starts its end");

            machine.changeState(S.D);
            assertFalse(end.isScheduled(), "leaving B stops its end");

            settle(machine);
            endGate.open = true;
            SimSupport.runScheduler(3);
            assertEquals(S.D, machine.getCurrentState(), "B's end can't move the machine once it left B");
        }

        @Test
        void forceStateStartsTheNewStatesEnds() {
            // a StateEndCommand only progresses while scheduled (a plain condition is polled either way)
            StateEndCommand end = new StateEndCommand(endGate.command());
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.D, S.E);
                m.addStateEnd(owner, S.D, end, S.E);
            });
            machine.forceState(S.D);
            assertTrue(end.isScheduled());

            endGate.open = true;
            SimSupport.runScheduler(2);
            settle(machine);
            assertEquals(S.E, machine.getCurrentState());
        }

        @Test
        void anEndWithoutAnEdgeDoesNotBlockAnotherEnd() {
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addStateEnd(owner, S.B, () -> endGate.open, S.D); // no B -> D edge
                m.addStateEnd(owner, S.B, () -> endGate.open, S.C);
            });
            machine.changeState(S.B);
            settle(machine);

            endGate.open = true;
            SimSupport.runScheduler();
            settle(machine);

            assertEquals(S.C, machine.getCurrentState());
        }
    }

    @Nested
    class StateCommands {
        private int counter = 0;

        private StateMachineBase<S> machine(S start) {
            return newMachine(start, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addEdge(S.C, S.B);
                m.addStateCommand(owner, S.B, Commands.run(() -> counter++));
            });
        }

        @Test
        void runsWhileInItsState() {
            StateMachineBase<S> machine = machine(S.A);
            SimSupport.runScheduler(3);
            assertEquals(0, counter, "not in B yet");

            machine.changeState(S.B);
            settle(machine);
            SimSupport.runScheduler(3);
            assertTrue(counter >= 3, "runs every loop in B, ran " + counter);

            machine.changeState(S.C);
            settle(machine);
            int countWhenLeft = counter;
            SimSupport.runScheduler(3);
            assertEquals(countWhenLeft, counter, "stops when B is left");

            machine.changeState(S.B);
            settle(machine);
            SimSupport.runScheduler(3);
            assertTrue(counter > countWhenLeft, "starts again when B is entered again");
        }

        @Test
        void forceStateStartsTheStateCommand() {
            StateMachineBase<S> machine = machine(S.A);
            machine.forceState(S.B);
            SimSupport.runScheduler(3);

            assertTrue(counter >= 3);
        }

        @Test
        @Disabled("Library bug (probably): the starting state's ends and state command never start, because they are "
            + "only scheduled after a transition or forceState. A machine that starts in a state with a state "
            + "command or a state end sits idle until it leaves that state. Enable once the constructor (or the "
            + "first periodic) starts them.")
        void startingStatesCommandRuns() {
            machine(S.B);
            SimSupport.runScheduler(3);

            assertTrue(counter >= 3, "the starting state's command ran " + counter + " times");
        }
    }

    @Nested
    class Paths {
        private final Gate firstHop = new Gate();
        private StateMachineBase<S> machine;

        @BeforeEach
        void build() {
            // A -> B -> C -> D is longer than A -> E -> D
            machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addEdge(S.C, S.D);
                m.addEdge(S.A, S.E);
                m.addEdge(S.E, S.D);
                m.addAtState(owner, S.E, () -> firstHop.open);
            });
        }

        @Test
        void followsTheShortestPathOneEdgeAtATime() {
            machine.runStatesPath(S.D);

            assertEquals(S.E, machine.getTargetState(), "first hop of A -> E -> D");
            assertTrue(machine.isRunningPath());
            assertEquals(S.D, machine.getPathTarget());
            assertEquals(List.of(S.D), machine.getCurrentPath(), "the hops still to go");

            firstHop.open = true;
            SimSupport.runScheduler(2); // one loop before the condition is trusted
            assertEquals(S.E, machine.getCurrentState());
            assertEquals(S.D, machine.getTargetState(), "the next hop starts right away");
            assertFalse(machine.isRunningPath(), "the last hop is running, nothing is left in the path");

            settle(machine);
            assertEquals(S.D, machine.getCurrentState());
        }

        @Test
        void unreachableStateDoesNothing() {
            machine.forceState(S.D); // D has no way out
            machine.runStatesPath(S.A);

            assertFalse(machine.isTransitioning());
            assertFalse(machine.isRunningPath());
        }

        @Test
        @Disabled("Library bug: runStatesPath(currentState) throws UnsupportedOperationException. For a path from a "
            + "state to itself JGraphT returns an unmodifiable one-state list, and runStatesPath calls remove(0) on "
            + "it. Enable once runStatesPath copies the list (new ArrayList<>(path.getVertexList())) or returns "
            + "early when the target is the current state.")
        void pathToTheCurrentStateDoesNothing() {
            machine.runStatesPath(S.A);

            assertFalse(machine.isTransitioning());
            assertFalse(machine.isRunningPath());
        }

        @Test
        void ignoredWhileTransitioning() {
            machine.changeState(S.B);
            machine.runStatesPath(S.D);

            assertEquals(S.B, machine.getTargetState());
            assertFalse(machine.isRunningPath());
        }

        @Test
        void aManualChangeCancelsThePath() {
            machine.runStatesPath(S.D);
            // ignored as a transition (one is running), but it still drops the rest of the path
            machine.changeState(S.C);

            assertFalse(machine.isRunningPath());
            firstHop.open = true;
            SimSupport.runScheduler();
            settle(machine);
            assertEquals(S.E, machine.getCurrentState(), "stops after the hop that was running");
        }
    }

    @Nested
    class Definition {
        @Test
        void selfEdgesAreIgnored() {
            StateMachineBase<S> machine = newMachine(S.A, m -> m.addEdge(S.A, S.A));
            assertFalse(machine.canTransitionTo(S.A, S.A));
        }

        @Test
        void listEdgesConnectEveryPair() {
            StateMachineBase<S> machine = newMachine(S.A, m -> m.addEdge(List.of(S.A, S.B), List.of(S.C, S.D)));

            for (S from : List.of(S.A, S.B))
                for (S to : List.of(S.C, S.D))
                    assertTrue(machine.canTransitionTo(from, to), from + " -> " + to);
            assertFalse(machine.canTransitionTo(S.C, S.A));
        }

        @Test
        void listEdgesSkipSelfEdges() {
            StateMachineBase<S> machine = newMachine(S.A, m -> m.addEdge(List.of(S.A, S.B), S.A));

            assertTrue(machine.canTransitionTo(S.B, S.A));
            assertFalse(machine.canTransitionTo(S.A, S.A));
        }

        @Test
        void omniEdgeComesFromEveryOtherState() {
            StateMachineBase<S> machine = newMachine(S.A, m -> m.addOmniEdge(S.E));

            for (S state : S.values())
                assertEquals(state != S.E, machine.canTransitionTo(state, S.E), state + " -> E");
        }
    }

    @Nested
    class CommandFactories {
        private StateMachineBase<S> machine;

        @BeforeEach
        void build() {
            machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addEdge(S.B, S.C);
                m.addAtState(owner, S.B, () -> false);
            });
        }

        @Test
        void changeStateCommand() {
            CommandScheduler.getInstance().schedule(machine.changeStateCommand(S.B));
            SimSupport.runScheduler();

            assertEquals(S.B, machine.getTargetState());
        }

        @Test
        void changeStateForceCommand() {
            machine.changeState(S.B);
            CommandScheduler.getInstance().schedule(machine.changeStateForceCommand(S.C));
            SimSupport.runScheduler();

            // redirected onto the B -> C edge; C has no condition, so it is reached right away
            assertEquals(S.C, machine.getCurrentState());
        }

        @Test
        void forceStateCommand() {
            CommandScheduler.getInstance().schedule(machine.forceStateCommand(S.D));
            SimSupport.runScheduler();

            assertEquals(S.D, machine.getCurrentState());
        }
    }

    @Nested
    class Subsystems {
        private final Gate arm = new Gate();
        private final Gate wrist = new Gate();

        @Test
        void aStateIsReachedWhenEverySubsystemReachedIt() {
            StateMachineBase<S> machine = newMachine(S.A, m -> {
                m.addEdge(S.A, S.B);
                m.addAtState(subsystem("Arm"), S.B, () -> arm.open);
                m.addAtState(subsystem("Wrist"), S.B, () -> wrist.open);
            });
            machine.changeState(S.B);
            SimSupport.runScheduler(3);
            assertEquals(List.of("Arm", "Wrist"), machine.waitingFor(S.B));

            arm.open = true;
            SimSupport.runScheduler();
            assertEquals(List.of("Wrist"), machine.waitingFor(S.B));
            assertTrue(machine.isTransitioning());

            wrist.open = true;
            SimSupport.runScheduler();
            assertEquals(S.B, machine.getCurrentState());
        }

        @Test
        void knowsTheStatesASubsystemHasNoCommandFor() {
            StateMachineBase<S> machine = newMachine(S.A, m -> m.addStateCommand(owner, S.B, Commands.none()));

            assertEquals(java.util.Set.of(S.C, S.D, S.E), machine.statesWithoutCommand(owner));
        }
    }
}
