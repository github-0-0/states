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

	// The substate each subsystem is in. Superstates that leave a subsystem out don't change it.
	private final Map<Subsystem, State> activeSubstates = new LinkedHashMap<>();

	private Superstate defaultState;
	private Superstate state; // null until the machine is started
	private Superstate targetState;

	public StateMachine(String key) {
		this.key = key;
	}

	public StateMachine registerSubsystem(
			Subsystem subsystem, Set<? extends State> substates) {
		Objects.requireNonNull(subsystem, "subsystem");

		if (defaultState != null) {
			throw new IllegalStateException("Register all subsystems before setting the default state");
		}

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
	
	/**
	 * Creates a superstate. A subsystem that is left out stays in the substate it was in, without
	 * exiting or entering it again.
	 */
	public Superstate createSuperstate(Substates substates, String key) {
		Superstate superstate = new Superstate(substates, this, key);
		substates.validateAgainst(this.substates);
 
		if (superstates.putIfAbsent(key, superstate) != null) {
			throw new IllegalArgumentException("Superstate already registered: " + key);
		}
 
		return superstate;
	}

	/**
	 * Sets the state that {@link #start} enters. This is not a goal: use {@link #setTarget} for that.
	 * It must set every subsystem, because there is no earlier substate to keep.
	 */
	public StateMachine setDefault(Superstate def) {
		requireRegistered(def);

		for (Subsystem subsystem : substates.keySet()) {
			if (!def.getSubstates().getStates().containsKey(subsystem)) {
				throw new IllegalArgumentException(
						"Default state " + def.getName() + " does not set " + subsystem.getKey());
			}
		}

		defaultState = def;
		return this;
	}

	/**
	 * Enters the default state. Until this is called, the machine does nothing. Call it when the mode
	 * that uses this machine begins; calling it again restarts the machine but keeps its target.
	 *
	 * <p>Nested machines are started by the machine above them, unless they are already running.
	 */
	public void start() {
		if (defaultState == null) {
			DogLog.logFault(key + " was started without a default state");
			return;
		}
		transitionTo(defaultState);
	}

	/** Makes a superstate of this nested machine its goal, and starts the machine if necessary. */
	void enterAsSubstate(Superstate target) {
		setTarget(target);
		if (state == null) {
			start();
		}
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

	/** The current state, or null if the machine has not been started. */
	public Superstate getState() {
		return state;
	}

	/** The current goal, or null if there is none. */
	public Superstate getTarget() {
		return targetState;
	}

	private void transitionTo(Superstate next) {
		Map<Subsystem, State> entering = next.getSubstates().getStates();

		for (Subsystem subsystem : entering.keySet()) {
			State previous = activeSubstates.get(subsystem);
			if (previous != null) {
				previous.onExit(subsystem);
			}
		}

		state = next;
		activeSubstates.putAll(entering);
		openDecisions();

		entering.forEach((subsystem, substate) -> substate.onEnter(subsystem));

		for (SmTrigger trigger : transitions.getOrDefault(state, Map.of()).values()) {
			trigger.reset();
		}
	}

	/**
	 * Opens the decisions on the next transition of the shortest path to the target, and closes all
	 * others. Later ones stay closed, since the current state may have another transition that uses them.
	 */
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

		if (current == state) {
			return; // already there
		}

		// Walk back to the first step out of the current state
		while (parent.get(current) != state) {
			current = parent.get(current);
		}

		for (SmDecision decision : transitions.get(state).get(current).getDecisions()) {
			decision.override(true);
		}
	}

	@Override
	public void periodic() {
		if (state == null) {
			return;
		}

		activeSubstates.forEach((subsystem, substate) -> substate.periodic(subsystem));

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
		if (state == null) {
			return;
		}

		DogLog.log(key + "/Superstate", state.getName());

		for (Entry<Subsystem, State> substate: activeSubstates.entrySet()) {
			DogLog.log(substate.getKey().getKey() + "/State", substate.getValue().getName());
		}

		for (Subsystem subsystem : substates.keySet()) {
			subsystem.log();
		}
	}
}