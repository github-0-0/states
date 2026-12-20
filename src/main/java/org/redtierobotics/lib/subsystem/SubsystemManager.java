package org.redtierobotics.lib.subsystem;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentLinkedQueue;

import dev.doglog.DogLog;

public class SubsystemManager {
	private static SubsystemManager instance;

	public static SubsystemManager getInstance() {
		if (instance == null) {
			instance = new SubsystemManager();
		}

		return instance;
	}

	List<Subsystem> subsystems = new ArrayList<>();
	Map<Subsystem, State<? extends Subsystem>> states = new HashMap<>();

	private static record Transition<S extends Subsystem>(
			S subsystem,
			State<S> nextState) {}

	ConcurrentLinkedQueue<Transition<?>> transitions = new ConcurrentLinkedQueue<>();

	private SubsystemManager() {}

	public void registerSubsystem(Subsystem subsystem) {
		subsystems.add(subsystem);

		State<? extends Subsystem> defaultState =
				subsystem.getDefaultState();

		states.put(subsystem, defaultState);
		defaultState.onEnter();
	}

	public void periodic() {
		Transition<?> transition;

		while ((transition = transitions.poll()) != null) {
			State<?> current = states.get(transition.subsystem());

			if (current == null) {
				throw new IllegalStateException("Subsystem not registered: " + transition.subsystem());
			}

			if (current == transition.nextState()) {
				continue;
			}

			current.onExit();
			states.put(transition.subsystem(), transition.nextState());
			transition.nextState().onEnter();
		}

		for (Subsystem subsystem : subsystems) {
			states.get(subsystem).periodic();
			DogLog.log("States/" + subsystem.getClass().getSimpleName(), states.get(subsystem).toString());
			subsystem.log();
		}
	}

	<S extends Subsystem> void transition(State<S> nextState) {
		transitions.add(
			new Transition<S>(nextState.getSubsystem(), nextState));
	}

	@SuppressWarnings("unchecked")
	public <S extends Subsystem> State<S> getState(S subsystem) {
		return (State<S>) states.get(subsystem);
	}
}
