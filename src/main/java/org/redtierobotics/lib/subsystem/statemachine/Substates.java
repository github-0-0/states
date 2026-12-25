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

	public void validateAgainst(Map<Subsystem, Set<State>> registered) {
		if (!states.keySet().equals(registered.keySet())) {
			throw new IllegalArgumentException("Superstate subsystem mismatch");
		}

		states.forEach((subsystem, state) -> {
			if (!registered.get(subsystem).contains(state)) {
				throw new IllegalArgumentException(
						"Unregistered state for subsystem: " + subsystem.getKey());
			}
		});
	}

	public void onEnter() {
		states.values().forEach(Substates::enter);
	}

	public void periodic() {
		states.values().forEach(Substates::run);
	}

	public void onExit() {
		states.values().forEach(Substates::exit);
	}

	public Map<Subsystem, State> getStates() {
		return states;
	}

	private static void enter(State state) {
		state.onEnter(state.getSubsystem());
	}

	private static void run(State state) {
		state.periodic(state.getSubsystem());
	}

	private static void exit(State state) {
		state.onExit(state.getSubsystem());
	}
}