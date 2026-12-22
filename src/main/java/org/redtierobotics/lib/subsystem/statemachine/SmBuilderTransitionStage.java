package org.redtierobotics.lib.subsystem.statemachine;
 
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import org.redtierobotics.lib.Trigger;
import org.redtierobotics.lib.subsystem.Substates;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.Superstate;
 
public class SmBuilderTransitionStage<E extends Enum<E> & Superstate> {
	private final Set<Subsystem> subsystems;
	private final Map<E, Substates> superstates;
	private final Map<E, Map<Trigger, E>> transitions;
 
	SmBuilderTransitionStage(
			Set<Subsystem> subsystems,
			Map<E, Substates> superstates,
			Map<E, Map<Trigger, E>> transitions) {
		this.subsystems = subsystems;
		this.superstates = superstates;
		this.transitions = transitions;
	}
 
	public SmBuilderTransitionStage<E> registerTransition(E first, Trigger trigger, E next) {
		Objects.requireNonNull(first, "first");
		Objects.requireNonNull(trigger, "trigger");
		Objects.requireNonNull(next, "next");
 
		Map<Trigger, E> outgoing = transitions.computeIfAbsent(first, k -> new LinkedHashMap<>());
 
		if (outgoing.putIfAbsent(trigger, next) != null) {
			throw new IllegalArgumentException(
					"Transition already registered for this state and trigger");
		}
 
		return this;
	}
 
	public StateMachine<E> setDefault(E def) {
		return new StateMachine<>(subsystems, superstates, transitions, def);
	}
}
 