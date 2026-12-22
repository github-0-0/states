package org.redtierobotics.lib.subsystem.statemachine;

import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.Map;
import java.util.Set;
import org.redtierobotics.lib.Trigger;
import org.redtierobotics.lib.subsystem.State;
import org.redtierobotics.lib.subsystem.Substates;
import org.redtierobotics.lib.subsystem.Subsystem;
import org.redtierobotics.lib.subsystem.Superstate;

public class SmBuilderSuperstateStage<E extends Enum<E> & Superstate> {
	private final Set<Subsystem> subsystems;
	private final Map<E, Substates> superstates = new LinkedHashMap<>();
	private final Map<E, Map<Trigger, E>> transitions = new LinkedHashMap<>();

	SmBuilderSuperstateStage(Map<Subsystem, Set<State<?>>> registered, Class<E> superstate) {
		subsystems = new LinkedHashSet<>(registered.keySet());

		for (E constant : superstate.getEnumConstants()) {
			Substates substates = constant.getSubstates();
			substates.validateAgainst(registered);
			superstates.put(constant, substates);
		}
	}

	private SmBuilderTransitionStage<E> build() {
		return new SmBuilderTransitionStage<>(subsystems, superstates, transitions);
	}

	public SmBuilderTransitionStage<E> registerTransition(E first, Trigger trigger, E next) {
		return build().registerTransition(first, trigger, next);
	}

	public StateMachine<E> setDefault(E def) {
		return build().setDefault(def);
	}
}