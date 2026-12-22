package org.redtierobotics.lib.subsystem.statemachine;
 
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;
import org.redtierobotics.lib.Trigger;
import org.redtierobotics.lib.subsystem.State;
import org.redtierobotics.lib.subsystem.Substates;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.Superstate;
 
public class SmBuilderSuperstateStage {
	private final Map<Subsystem, Set<State<?>>> registered;
	private final Map<Superstate, Substates> superstates = new LinkedHashMap<>();
	private final Map<Superstate, Map<Trigger, Superstate>> transitions = new LinkedHashMap<>();
 
	SmBuilderSuperstateStage(Map<Subsystem, Set<State<?>>> registered) {
		this.registered = new LinkedHashMap<>(registered);
	}
 
	public SmBuilderSuperstateStage registerSuperstate(Superstate superstate) {
		Substates substates = superstate.getSubstates();
		substates.validateAgainst(registered);
 
		if (superstates.putIfAbsent(superstate, substates) != null) {
			throw new IllegalArgumentException("Superstate already registered: " + superstate);
		}
 
		return this;
	}
 
	private SmBuilderTransitionStage build() {
		return new SmBuilderTransitionStage(registered.keySet(), superstates, transitions);
	}
 
	public SmBuilderTransitionStage registerTransition(Superstate first, Trigger trigger, Superstate next) {
		return build().registerTransition(first, trigger, next);
	}
 
	public StateMachine setDefault(Superstate def) {
		return build().setDefault(def);
	}
}