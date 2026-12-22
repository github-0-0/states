package org.redtierobotics.lib.subsystem;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;

public final class Substates {
	private final Map<Subsystem, State<?>> states;

	private Substates(Map<Subsystem, State<?>> states) {
		this.states = states;
	}

	public static Substates of(State<?>... states) {
		Map<Subsystem, State<?>> bySubsystem = new LinkedHashMap<>();

		for (State<?> state : states) {
			Subsystem subsystem = state.getSubsystem();

			if (bySubsystem.putIfAbsent(subsystem, state) != null) {
				throw new IllegalArgumentException("Duplicate subsystem: " + subsystem.getKey());
			}
		}

		return new Substates(bySubsystem);
	}

	public Superstate getSuperstate() {
		return new Superstate(this);
	}

	public void validateAgainst(Map<Subsystem, Set<State<?>>> registered) {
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

	private static <S extends Subsystem> void enter(State<S> state) {
		state.onEnter(state.getSubsystem());
	}

	private static <S extends Subsystem> void run(State<S> state) {
		state.periodic(state.getSubsystem());
	}

	private static <S extends Subsystem> void exit(State<S> state) {
		state.onExit(state.getSubsystem());
	}
}