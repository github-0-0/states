package org.redtierobotics.lib.subsystem.statemachine;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import org.redtierobotics.lib.Trigger;
import org.redtierobotics.lib.subsystem.Substates;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.Superstate;

public class SmBuilderTransitionStage {
	private final Set<Subsystem> subsystems;
	private final Map<Superstate, Substates> superstates;
	private final Map<Superstate, Map<Trigger, Superstate>> transitions;

	SmBuilderTransitionStage(
			Set<Subsystem> subsystems,
			Map<Superstate, Substates> superstates,
			Map<Superstate, Map<Trigger, Superstate>> transitions) {
		this.subsystems = subsystems;
		this.superstates = superstates;
		this.transitions = transitions;
	}

	public SmBuilderTransitionStage registerTransition(Superstate first, Trigger trigger, Superstate next) {
		requireRegistered(first);
		Objects.requireNonNull(trigger, "trigger");
		requireRegistered(next);

		Map<Trigger, Superstate> outgoing = transitions.computeIfAbsent(first, k -> new LinkedHashMap<>());

		if (outgoing.putIfAbsent(trigger, next) != null) {
			throw new IllegalArgumentException(
					"Transition already registered for this state and trigger");
		}

		return this;
	}

	public StateMachine setDefault(Superstate def) {
		requireRegistered(def);
		return new StateMachine(subsystems, superstates, transitions, def);
	}

	// Also rejects null, which is never registered
	private void requireRegistered(Superstate superstate) {
		if (!superstates.containsKey(superstate)) {
			throw new IllegalArgumentException("Superstate is not registered: " + superstate);
		}
	}
}