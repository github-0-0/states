package org.redtierobotics.lib.subsystem.statemachine;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;

import org.redtierobotics.lib.subsystem.Subsystem;

public final class Substates {
	private final Map<Subsystem, State> states;

	private Substates(Map<Subsystem, State> states) {
		this.states = states;
	}

	public static Substates of(State... states) {
		Map<Subsystem, State> bySubsystem = new LinkedHashMap<>();

		for (State state : states) {
			Subsystem subsystem = state.getSubsystem();

			if (bySubsystem.putIfAbsent(subsystem, state) != null) {
				throw new IllegalArgumentException("Duplicate subsystem: " + subsystem.getKey());
			}
		}

		return new Substates(bySubsystem);
	}

	/** Checks that every subsystem and state is registered. Subsystems may be left out. */
	public void validateAgainst(Map<Subsystem, Set<State>> registered) {
		states.forEach((subsystem, state) -> {
			if (!registered.containsKey(subsystem)) {
				throw new IllegalArgumentException("Unregistered subsystem: " + subsystem.getKey());
			}

			if (!registered.get(subsystem).contains(state)) {
				throw new IllegalArgumentException(
						"Unregistered state for subsystem: " + subsystem.getKey());
			}
		});
	}

	public Map<Subsystem, State> getStates() {
		return states;
	}
}