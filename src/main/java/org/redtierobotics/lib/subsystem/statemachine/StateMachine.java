package org.redtierobotics.lib.subsystem.statemachine;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.LinkedList;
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
		transitionTo(defaultState, true);
	}

	/**
	 * Makes a superstate of this nested machine its goal, and starts the machine if necessary.
	 *
	 * @param parentStarting whether the machine above is entering its default state in {@link
	 *     #start}. It then can't know where this machine was left, so if this machine is already
	 *     running and has no path to the target, it keeps its state and has no goal until the machine
	 *     above moves on.
	 */
	void enterAsSubstate(Superstate target, boolean parentStarting) {
		if (parentStarting && state != null && !canReach(target)) {
			targetState = null;
			openDecisions();
			return;
		}

		setTarget(target);
		if (state == null) {
			start();
		}
	}

	/**
	 * Whether the registered transitions lead from the current state to the target. The current state
	 * itself counts as reachable. Before the machine is started, this searches from the default
	 * state.
	 */
	public boolean canReach(Superstate target) {
		requireRegistered(target);
		return findPath(searchStart(), target) != null;
	}

	/**
	 * Sets the goal, and opens the decisions that lead to it.
	 *
	 * @throws IllegalStateException if the target can't be reached, see {@link #canReach}. Nothing
	 *     changes in that case.
	 */
	public void setTarget(Superstate target) {
		if (!canReach(target)) {
			Superstate from = searchStart();
			throw new IllegalStateException(
					key
							+ " can't reach "
							+ target.getName()
							+ " from "
							+ (from == null ? "nowhere: it has no default state" : from.getName())
							+ (state == null ? " (not started)" : ""));
		}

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

	/**
	 * The current state, or the default state (null if not set) if the machine has not been started.
	 */
	private Superstate searchStart() {
		return state != null ? state : defaultState;
	}

	/**
	 * @param starting whether this enters the default state in {@link #start}
	 */
	private void transitionTo(Superstate next, boolean starting) {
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

		entering.forEach(
				(subsystem, substate) -> {
					if (starting && substate instanceof Superstate) {
						((Superstate) substate).onParentStart();
					} else {
						substate.onEnter(subsystem);
					}
				});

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

		List<Superstate> path = findPath(state, targetState);

		if (path == null || path.isEmpty()) {
			return; // the target can't be reached from here, or the machine is already there
		}

		for (SmDecision decision : transitions.get(state).get(path.get(0)).getDecisions()) {
			decision.override(true);
		}
	}

	/**
	 * Finds the shortest path along the registered transitions.
	 *
	 * @return the states after the first one, up to and including the target. Empty if both are the
	 *     same, null if there is no path.
	 */
	private List<Superstate> findPath(Superstate from, Superstate target) {
		if (from == null) {
			return null;
		}

		Queue<Superstate> open = new ArrayDeque<>();
		Set<Superstate> visited = new HashSet<>();
		Map<Superstate, Superstate> parent = new HashMap<>();
		open.add(from);
		visited.add(from);

		Superstate current;
		while ((current = open.poll()) != target && current != null) {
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
			return null;
		}

		LinkedList<Superstate> path = new LinkedList<>();
		for (; current != from; current = parent.get(current)) {
			path.addFirst(current);
		}
		return path;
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
					transitionTo(transition.getKey(), false);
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