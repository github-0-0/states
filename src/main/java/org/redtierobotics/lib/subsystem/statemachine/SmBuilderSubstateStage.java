package org.redtierobotics.lib.subsystem.statemachine;
 
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import org.redtierobotics.lib.subsystem.State;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.Superstate;
 
public class SmBuilderSubstateStage {
	private final Map<Subsystem, Set<State<?>>> substates = new LinkedHashMap<>();
 
	SmBuilderSubstateStage() {}
 
	public <S extends Subsystem> SmBuilderSubstateStage registerSubsystem(
			S subsystem, Set<? extends State<S>> substates) {
		Objects.requireNonNull(subsystem, "subsystem");
 
		// copyOf rejects a null set and null elements
		Set<State<?>> states = Set.copyOf(substates);
 
		if (states.isEmpty()) {
			throw new IllegalArgumentException("Subsystem must have at least one state");
		}
 
		if (this.substates.putIfAbsent(subsystem, states) != null) {
			throw new IllegalArgumentException("Subsystem already registered");
		}
 
		return this;
	}
 
	public <E extends Enum<E> & Superstate> SmBuilderSuperstateStage<E> registerSuperstate(
			Class<E> superstate) {
		return new SmBuilderSuperstateStage<>(substates, superstate);
	}
}
 