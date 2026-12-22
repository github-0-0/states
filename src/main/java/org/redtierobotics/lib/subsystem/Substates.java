package org.redtierobotics.lib.subsystem;
 
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
 
public final class Substates {
	public record Entry<S extends Subsystem>(S subsystem, State<S> state) {
		public Entry {
			Objects.requireNonNull(subsystem, "subsystem");
			Objects.requireNonNull(state, "state");
		}
 
		private void onEnter() {
			state.onEnter(subsystem);
		}
 
		private void periodic() {
			state.periodic(subsystem);
		}
 
		private void onExit() {
			state.onExit(subsystem);
		}
	}
 
	private final Map<Subsystem, Entry<?>> entries;
 
	private Substates(Map<Subsystem, Entry<?>> entries) {
		this.entries = entries;
	}
 
	public static <S extends Subsystem> Entry<S> entry(S subsystem, State<S> state) {
		return new Entry<>(subsystem, state);
	}
 
	public static Substates of(Entry<?>... entries) {
		Map<Subsystem, Entry<?>> bySubsystem = new LinkedHashMap<>();
 
		for (Entry<?> entry : entries) {
			if (bySubsystem.putIfAbsent(entry.subsystem(), entry) != null) {
				throw new IllegalArgumentException("Duplicate subsystem: " + entry.subsystem());
			}
		}
 
		return new Substates(bySubsystem);
	}
 
	public void validateAgainst(Map<Subsystem, Set<State<?>>> registered) {
		if (!entries.keySet().equals(registered.keySet())) {
			throw new IllegalArgumentException("Superstate subsystem mismatch");
		}
 
		for (Entry<?> entry : entries.values()) {
			if (!registered.get(entry.subsystem()).contains(entry.state())) {
				throw new IllegalArgumentException(
						"Unregistered state for subsystem: " + entry.subsystem());
			}
		}
	}
 
	public void onEnter() {
		entries.values().forEach(Entry::onEnter);
	}
 
	public void periodic() {
		entries.values().forEach(Entry::periodic);
	}
 
	public void onExit() {
		entries.values().forEach(Entry::onExit);
	}
}
 