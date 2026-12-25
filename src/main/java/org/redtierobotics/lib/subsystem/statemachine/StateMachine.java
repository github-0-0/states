package org.redtierobotics.lib.subsystem.statemachine;

import java.util.ArrayDeque;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Map.Entry;
import java.util.Objects;
import java.util.PriorityQueue;
import java.util.Queue;
import java.util.Set;

import org.redtierobotics.lib.subsystem.Decision;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.Trigger;

import dev.doglog.DogLog;

public class StateMachine implements Subsystem {
	private final String key;

	private final Set<Subsystem> subsystems = new HashSet<>();
	private final Map<Subsystem, Set<State>> substates = new HashMap<>();

	private final Map<String, Superstate> superstates = new HashMap<>();
	private final Map<Superstate, Map<Superstate, Trigger>> transitions = new LinkedHashMap<>(); 
	private final Set<Decision> decisions = new HashSet<>();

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

	public StateMachine setDefault(Superstate def) {
		requireRegistered(def);
		state = def;
		targetState = def;
		return this;
	}

	public void setTarget(Superstate target) {
		requireRegistered(target);
		targetState = target;
		openDecisions();
	}
 
	public StateMachine registerTransition(Superstate first, Trigger trigger, Superstate next) {
		requireRegistered(first);
		Objects.requireNonNull(trigger, "trigger");
		if (trigger instanceof Decision) {
			decisions.add((Decision) trigger);
		}
		requireRegistered(next);

		Map<Superstate, Trigger> outgoing = transitions.computeIfAbsent(first, k -> new LinkedHashMap<>());

		if (outgoing.putIfAbsent(next, trigger) != null) {
			throw new IllegalArgumentException(
					"Transition already registered for this state and trigger");
		}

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

	private void openDecisions() {
		for (Decision decision : decisions) {
			decision.override(false);
		}

		Queue<Superstate> open = new ArrayDeque<>();
		Set<Superstate> visited = new HashSet<>();
		Map<Superstate, Superstate> parent = new HashMap<>();
		open.add(state);

		Superstate current;
		while ((current = open.poll()) != targetState && current != null) {
			Map<Superstate, Trigger> options = transitions.get(current);
			for (Superstate option : options.keySet()) {
				if (!visited.contains(option)) {
					open.add(option);
					parent.put(option, current);
				}
			}
		}

		if (current == targetState) {
			Superstate backtrack = current;
			Superstate backtrack2;
			while ((backtrack2 = parent.get(backtrack)) != targetState) {
				Trigger trigger = transitions.get(backtrack2).get(backtrack);
				if (trigger instanceof Decision) {
					((Decision) trigger).override(true);
				}
				backtrack = backtrack2;
			}
		}
	}

	@Override
	public void periodic() {
		runPeriodic(state);

		Map<Superstate, Trigger> outgoing = transitions.get(state);

		if (outgoing != null) {
			for (Entry<Superstate, Trigger> transition : outgoing.entrySet()) {
				if (transition.getValue().getAsBoolean()) {
					transitionTo(transition.getKey());
					break;
				}
			}
		}
	}

	@Override
	public void log() {
		DogLog.log(key + "/Superstate", state.getName());

		for (Entry<Subsystem, State> substate: state.getSubstates().getStates().entrySet()) {
			DogLog.log(substate.getKey().getKey() + "/State", substate.getValue().getName());
		}

		for (Subsystem subsystem : subsystems) {
			subsystem.log();
		}
	}
}