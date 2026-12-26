package org.redtierobotics.lib.subsystem.statemachine;

import org.redtierobotics.lib.subsystem.Subsystem;

public class Superstate implements State {
    private Substates substates;
    private StateMachine stateMachine;
    private String name; 

    public Superstate(Substates substates, StateMachine stateMachine, String name) {
        this.substates = substates;
        this.stateMachine = stateMachine;
        this.name = name;
    }

    public Substates getSubstates() { 
        return substates; 
    }

    @Override
    public Subsystem getSubsystem() {
        return stateMachine;
    }

    @Override
    public String getName() {
        return name;
    }

    /** Entered as a substate of a parent machine: becomes the goal of its own machine. */
    @Override
    public void onEnter(Subsystem subsystem) {
        stateMachine.enterAsSubstate(this, false);
    }

    /** Like {@link #onEnter}, but for the default state of a parent machine that is starting. */
    void onParentStart() {
        stateMachine.enterAsSubstate(this, true);
    }
}