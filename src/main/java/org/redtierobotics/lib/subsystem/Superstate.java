package org.redtierobotics.lib.subsystem;

public record Superstate(Substates substates) {
    public Substates getSubstates() { 
        return substates; 
    }
}