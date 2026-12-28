package first.lib.NinjasLib.statemachine;

/**
 * A part of the robot that says for itself what it does in the states of a shared {@link StateMachineBase}.
 * <p>
 * Use it when one state machine drives several subsystems: the edges are defined in one place (usually
 * {@code RobotContainer}), and each subsystem adds its own state commands, at-state conditions and state ends.
 *
 * @param <StateEnum> The enum type of the states of the machine.
 */
public interface StateSubsystem<StateEnum extends Enum<StateEnum>> {
    /**
     * Add this subsystem's state commands, at-state conditions and state ends to the state machine.
     * Called once, after the subsystem was created.
     *
     * @param machine The state machine to add to.
     */
    void defineStates(StateMachineBase<StateEnum> machine);
}
