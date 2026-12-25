package org.redtierobotics.lib.subsystem.statemachine;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Map.Entry;
import java.util.Objects;
import java.util.Queue;
import java.util.Set;

import org.redtierobotics.lib.subsystem.Subsystem;

import dev.doglog.DogLog;

public class StateMachine implements Subsystem {
	private final String key;

	private final Map<Subsystem, Set<State>> substates = new LinkedHashMap<>();

	private final Map<String, Superstate> superstates = new HashMap<>();
	private final Map<Superstate, Map<Superstate, SmTrigger>> transitions = new LinkedHashMap<>(); 
	private final Set<SmDecision> decisions = new HashSet<>();

	private Superstate state;
	private Superstate targetState;

	public StateMachine(String key) {
		this.key = key;
	}

	public StateMachine registerSubsystem(
			Subsystem subsystem, Set<? extends State> substates) {
		Objects.requireNonNull(subsystem, "subsystem");

		// copyOf rejects a null set and null elements
		Set<State> states = Set.copyOf(substates);

		for (State state : substates) {
			if (state.getSubsystem() != subsystem) {
				throw new IllegalArgumentException(
						"State " + state + " does not belong to " + subsystem.getKey());
			}
		}

		if (states.isEmpty()) {
			throw new IllegalArgumentException("Subsystem must have at least one state");
		}

		if (this.substates.putIfAbsent(subsystem, states) != null) {
			throw new IllegalArgumentException("Subsystem already registered");
		}

		return this;
	}
	
	public Superstate createSuperstate(Substates substates, String key) {
		Superstate superstate = new Superstate(substates, this, key);
		substates.validateAgainst(this.substates);
 
		if (superstates.putIfAbsent(key, superstate) != null) {
			throw new IllegalArgumentException("Superstate already registered: " + key);
		}
 
		return superstate;
	}

	/** Sets the starting state and enters it. This is not a goal: use {@link #setTarget} for that. */
	public StateMachine setDefault(Superstate def) {
		requireRegistered(def);
		if (state != null) {
			throw new IllegalStateException("Default state already set");
		}
		state = def;
		openDecisions();
		runEnter(state);
		return this;
	}

	public void setTarget(Superstate target) {
		requireRegistered(target);
		targetState = target;
		openDecisions();
	}
 
	public StateMachine registerTransition(Superstate first, SmTrigger trigger, Superstate next) {
		requireRegistered(first);
		Objects.requireNonNull(trigger, "trigger");
		requireRegistered(next);

		Map<Superstate, SmTrigger> outgoing = transitions.computeIfAbsent(first, k -> new LinkedHashMap<>());

		if (outgoing.putIfAbsent(next, trigger) != null) {
			throw new IllegalArgumentException(
					"Transition already registered for this state and trigger");
		}
		decisions.addAll(trigger.getDecisions());

		return this;
	} 
	
	private void requireRegistered(Superstate superstate) {
		if (!superstates.containsValue(superstate)) {
			throw new IllegalArgumentException("Superstate is not registered: " + superstate);
		}
	}

	public String getKey() {
		return key;
	}

	private void runEnter(Superstate state) {
		state.getSubstates().onEnter();
	}

	private void runPeriodic(Superstate state) {
		state.getSubstates().periodic();
	}

	private void runExit(Superstate state) {
		state.getSubstates().onExit();
	}

	private void transitionTo(Superstate next) {
		runExit(state);

		state = next;
		openDecisions();

		runEnter(state);
	}

	/** Opens the decisions on the shortest path to the target, and closes all others. */
	private void openDecisions() {
		for (SmDecision decision : decisions) {
			decision.override(false);
		}

		if (state == null || targetState == null) {
			return;
		}

		Queue<Superstate> open = new ArrayDeque<>();
		Set<Superstate> visited = new HashSet<>();
		Map<Superstate, Superstate> parent = new HashMap<>();
		open.add(state);
		visited.add(state);

		Superstate current;
		while ((current = open.poll()) != targetState && current != null) {
			List<Superstate> options =
					new ArrayList<>(transitions.getOrDefault(current, Map.of()).keySet());
			options.sort(Comparator.comparing(Superstate::getName));

			for (Superstate option : options) {
				if (visited.add(option)) {
					open.add(option);
					parent.put(option, current);
				}
			}
		}

		if (current == null) {
			return; // the target can't be reached from here
		}

		while (current != state) {
			Superstate previous = parent.get(current);
			for (SmDecision decision : transitions.get(previous).get(current).getDecisions()) {
				decision.override(true);
			}
			current = previous;
		}
	}

	@Override
	public void periodic() {
		runPeriodic(state);

		Map<Superstate, SmTrigger> outgoing = transitions.get(state);

		if (outgoing != null) {
			for (Entry<Superstate, SmTrigger> transition : outgoing.entrySet()) {
				if (transition.getValue().getAsBoolean()) {
					transitionTo(transition.getKey());
					break;
				}
			}
		}

		for (Subsystem subsystem : substates.keySet()) {
			subsystem.periodic();
		}
	}

	@Override
	public void log() {
		DogLog.log(key + "/Superstate", state.getName());

		for (Entry<Subsystem, State> substate: state.getSubstates().getStates().entrySet()) {
			DogLog.log(substate.getKey().getKey() + "/State", substate.getValue().getName());
		}

		for (Subsystem subsystem : substates.keySet()) {
			subsystem.log();
		}
	}
}