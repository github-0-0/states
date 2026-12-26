package org.redtierobotics.lib.subsystem.statemachine;

import static org.wpilib.units.Units.Seconds;

import java.util.HashSet;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;

public class SmTrigger implements BooleanSupplier {
	private final BooleanSupplier condition;
	private final String name;
	private final Set<SmDecision> decisions;
	private final Runnable onReset;

	public SmTrigger(BooleanSupplier condition, String name) {
		this(condition, name, Set.of(), () -> {});
	}

	private SmTrigger(
			BooleanSupplier condition, String name, Set<SmDecision> decisions, Runnable onReset) {
		this.condition = Objects.requireNonNull(condition);
		this.name = name;
		this.decisions = decisions;
		this.onReset = onReset;
	}

	/** Fires once the state it leads out of has been active for this long. */
	public static SmTrigger timer(Time duration) {
		return timer(duration, "After " + duration.toShortString());
	}

	/** Fires once the state it leads out of has been active for this long. */
	public static SmTrigger timer(Time duration, String key) {
		Timer timer = new Timer(); // doesn't run until the first reset
		return new SmTrigger(
				() -> timer.isRunning() && timer.hasElapsed(duration), key, Set.of(), timer::restart);
	}

	/**
	 * Forgets everything this trigger remembers from earlier readings. The state machine calls this on
	 * all triggers that lead out of a state when it enters that state. Combined triggers also reset the
	 * triggers they were made from. A plain trigger remembers nothing, so this does nothing.
	 */
	public void reset() {
		onReset.run();
	}

	private void resetWith(BooleanSupplier other) {
		reset();
		if (other instanceof SmTrigger) {
			((SmTrigger) other).reset();
		}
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

	// These use & and | rather than && and ||, so that both sides are always read. A debounce or edge
	// on the second side would otherwise miss readings.
	public SmTrigger and(BooleanSupplier other, String key) {
		return new SmTrigger(
				() -> getAsBoolean() & other.getAsBoolean(),
				key,
				decisionsWith(other),
				() -> resetWith(other));
	}

	public SmTrigger or(BooleanSupplier other, String key) {
		return new SmTrigger(
				() -> getAsBoolean() | other.getAsBoolean(),
				key,
				decisionsWith(other),
				() -> resetWith(other));
	}

	public SmTrigger not(String key) {
		return new SmTrigger(() -> !getAsBoolean(), key, Set.of(), this::reset);
	}

	public SmTrigger debounce(Time duration, String key) {
		return debounce(duration, Debouncer.DebounceType.RISING, key);
	}

	public SmTrigger debounce(Time duration, Debouncer.DebounceType type, String key) {
		var debounced =
				new BooleanSupplier() {
					// Created at the first true reading: until then the result is false for every type, and
					// the time before that reading must not count
					private Debouncer debouncer = null;

					@Override
					public boolean getAsBoolean() {
						boolean current = SmTrigger.this.getAsBoolean();
						if (debouncer == null) {
							if (!current) {
								return false;
							}
							debouncer = new Debouncer(duration.in(Seconds), type);
						}
						return debouncer.calculate(current);
					}

					void reset() {
						debouncer = null;
						SmTrigger.this.reset();
					}
				};
		return new SmTrigger(debounced, key, getDecisions(), debounced::reset);
	}

	public SmTrigger risingEdge(String key) {
		var edge =
				new BooleanSupplier() {
					private Boolean previous = null;

					@Override
					public boolean getAsBoolean() {
						boolean current = SmTrigger.this.getAsBoolean();
						boolean rising = previous != null && current && !previous;
						previous = current;
						return rising;
					}

					void reset() {
						previous = null;
						SmTrigger.this.reset();
					}
				};
		return new SmTrigger(edge, key, getDecisions(), edge::reset);
	}

	public SmTrigger fallingEdge(String key) {
		var edge =
				new BooleanSupplier() {
					private Boolean previous = null;

					@Override
					public boolean getAsBoolean() {
						boolean current = SmTrigger.this.getAsBoolean();
						boolean falling = previous != null && !current && previous;
						previous = current;
						return falling;
					}

					void reset() {
						previous = null;
						SmTrigger.this.reset();
					}
				};
		return new SmTrigger(edge, key, Set.of(), edge::reset);
	}
}
