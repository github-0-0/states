package org.redtierobotics.lib.subsystem.statemachine;

import java.util.Set;

import org.redtierobotics.lib.subsystem.Subsystem;

public class SmBuilder {
    private String key;
	public SmBuilder(String key) {
        this.key = key;
    }

	public <S extends Subsystem> SmBuilderSubstateStage registerSubsystem(
			S subsystem, Set<? extends State<S>> substates) {
		return new SmBuilderSubstateStage(key).registerSubsystem(subsystem, substates);
	}
}
