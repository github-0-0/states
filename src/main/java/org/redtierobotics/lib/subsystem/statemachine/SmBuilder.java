package org.redtierobotics.lib.subsystem.statemachine;

import java.util.Set;
import org.redtierobotics.lib.subsystem.State;
import org.redtierobotics.lib.subsystem.Subsystem;

public class SmBuilder {
	public SmBuilder() {}

	public <S extends Subsystem> SmBuilderSubstateStage registerSubsystem(
			S subsystem, Set<? extends State<S>> substates) {
		return new SmBuilderSubstateStage().registerSubsystem(subsystem, substates);
	}
}
