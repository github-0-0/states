package org.redtierobotics.lib.subsystem.statemachine;

import static org.wpilib.units.Units.Seconds;

import java.util.HashSet;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Time;

public class SmTrigger implements BooleanSupplier {
	private final BooleanSupplier condition;
	private final String name;
	private final Set<SmDecision> decisions;

	public SmTrigger(BooleanSupplier condition, String name) {
		this(condition, name, Set.of());
	}

	private SmTrigger(BooleanSupplier condition, String name, Set<SmDecision> decisions) {
		this.condition = Objects.requireNonNull(condition);
		this.name = name;
		this.decisions = decisions;
	}

	/**
	 * The decisions that must be opened for this trigger to fire. Combined triggers keep the decisions
	 * they were made from, except for {@link #not} and {@link #fallingEdge}, where opening the decision
	 * would block the trigger instead.
	 */
	public Set<SmDecision> getDecisions() {
		return decisions;
	}

	private Set<SmDecision> decisionsWith(BooleanSupplier other) {
		Set<SmDecision> combined = new HashSet<>(getDecisions());
		if (other instanceof SmTrigger) {
			combined.addAll(((SmTrigger) other).getDecisions());
		}
		return combined;
	}

	@Override
	public boolean getAsBoolean() {
		return condition.getAsBoolean();
	}

	public String getName() {
		return name;
	}

	public SmTrigger and(SmTrigger other) {
		return and(other, name + "&&" + other.getName());
	} 

	public SmTrigger or(SmTrigger other) {
		return or(other, name + "||" + other.getName());
	} 

	public SmTrigger not() {
		return not("!" + name);
	} 

	public SmTrigger debounce(Time duration) {
		return debounce(duration, name + " Debounced " + duration.toShortString());
	}

	public SmTrigger risingEdge() {
		return risingEdge(name + " rising");
	}

	public SmTrigger fallingEdge() {
		return fallingEdge(name + " falling");
	}

	public SmTrigger and(BooleanSupplier other, String key) {
		return new SmTrigger(() -> getAsBoolean() && other.getAsBoolean(), key, decisionsWith(other));
	}

	public SmTrigger or(BooleanSupplier other, String key) {
		return new SmTrigger(() -> getAsBoolean() || other.getAsBoolean(), key, decisionsWith(other));
	}

	public SmTrigger not(String key) {
		return new SmTrigger(() -> !getAsBoolean(), key);
	}

	public SmTrigger debounce(Time duration, String key) {
		return debounce(duration, Debouncer.DebounceType.RISING, key);
	}

	public SmTrigger debounce(Time duration, Debouncer.DebounceType type, String key) {
		var debouncer = new Debouncer(duration.in(Seconds), type);
		return new SmTrigger(() -> debouncer.calculate(getAsBoolean()), key, getDecisions());
	}

	public SmTrigger risingEdge(String key) {
		return new SmTrigger(
				new BooleanSupplier() {
					private Boolean previous = null;

					@Override
					public boolean getAsBoolean() {
						boolean current = SmTrigger.this.getAsBoolean();
						boolean rising = previous != null && current && !previous;
						previous = current;
						return rising;
					}
				}, key, getDecisions());
	}

	public SmTrigger fallingEdge(String key) {
		return new SmTrigger(
				new BooleanSupplier() {
					private Boolean previous = null;

					@Override
					public boolean getAsBoolean() {
						boolean current = SmTrigger.this.getAsBoolean();
						boolean falling = previous != null && !current && previous;
						previous = current;
						return falling;
					}
				}, key);
	}
}
