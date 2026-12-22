package org.redtierobotics.lib.subsystem.statemachine;
 
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Map.Entry;
import java.util.Set;
import org.redtierobotics.lib.Trigger;
import org.redtierobotics.lib.subsystem.Substates;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.Superstate;
 
public class StateMachine<E extends Enum<E> & Superstate> {
	private final Set<Subsystem> subsystems;
 
	private final Map<E, Substates> superstates;
	private final Map<E, Map<Trigger, E>> transitions;
 
	private E state;
 
	StateMachine(
			Set<Subsystem> subsystems,
			Map<E, Substates> superstates,
			Map<E, Map<Trigger, E>> transitions,
			E def) {
		this.subsystems = subsystems;
		this.superstates = superstates;
 
		// Copy so that later builder calls can't change this machine
		this.transitions = new LinkedHashMap<>();
		transitions.forEach(
				(source, outgoing) -> this.transitions.put(source, new LinkedHashMap<>(outgoing)));
 
		this.state = def;
		runEnter(state);
	}
 
	private void runEnter(E state) {
		superstates.get(state).onEnter();
	}
 
	private void runPeriodic(E state) {
		superstates.get(state).periodic();
	}
 
	private void runExit(E state) {
		superstates.get(state).onExit();
	}
 
	private void transitionTo(E next) {
		runExit(state);
 
		state = next;
 
		runEnter(state);
	}
 
	public void periodic() {
		runPeriodic(state);
 
		Map<Trigger, E> outgoing = transitions.get(state);
 
		if (outgoing != null) {
			for (Entry<Trigger, E> transition : outgoing.entrySet()) {
				if (transition.getKey().getAsBoolean()) {
					transitionTo(transition.getValue());
					break;
				}
			}
		}
 
		for (Subsystem subsystem : subsystems) {
			subsystem.log();
		}
	}
}
 