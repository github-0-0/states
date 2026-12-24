package org.redtierobotics.lib.subsystem.statemachine;

public record Superstate(Substates substates, String name) {
    public Substates getSubstates() { 
        return substates; 
    }
}