package frc.robot.subsystems;

import frc.lib.NinjasLib.statemachine.StateMachineBase;
import frc.robot.States;

/** A subsystem that says for itself what it does in the states of the robot. */
public interface StateSubsystem {
    /** Add this subsystem's state commands, at-state conditions and state ends to the robot's state machine. */
    void defineStates(StateMachineBase<States> machine);
}
