package org.redtierobotics.lib.subsystem;

import static org.wpilib.units.Units.Seconds;

import java.util.Objects;
import java.util.function.BooleanSupplier;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Time;

public class Trigger implements BooleanSupplier {
	private final BooleanSupplier condition;
	private final String name;

	public Trigger(BooleanSupplier condition, String name) {
		this.condition = Objects.requireNonNull(condition);
		this.name = name;
	}

	@Override
	public boolean getAsBoolean() {
		return condition.getAsBoolean();
	}

	public String getName() {
		return name;
	}

	public Trigger and(Trigger other) {
		return and(other, name + "&&" + other.getName());
	} 

	public Trigger or(Trigger other) {
		return and(other, name + "||" + other.getName());
	} 

	public Trigger not(Trigger other) {
		return and(other, "!" + name);
	} 

	public Trigger debounce(Time duration) {
		return debounce(duration, name + " Debounced " + duration.toShortString());
	}

	public Trigger risingEdge() {
		return risingEdge(name + " rising");
	}

	public Trigger fallingEdge() {
		return fallingEdge(name + " falling");
	}

	public Trigger and(BooleanSupplier other, String key) {
		return new Trigger(() -> getAsBoolean() && other.getAsBoolean(), key);
	}

	public Trigger or(BooleanSupplier other, String key) {
		return new Trigger(() -> getAsBoolean() || other.getAsBoolean(), key);
	}

	public Trigger negate(String key) {
		return new Trigger(() -> !getAsBoolean(), key);
	}

	public Trigger debounce(Time duration, String key) {
		return debounce(duration, Debouncer.DebounceType.RISING, key);
	}

	public Trigger debounce(Time duration, Debouncer.DebounceType type, String key) {
		var debouncer = new Debouncer(duration.in(Seconds), type);
		return new Trigger(() -> debouncer.calculate(getAsBoolean()), key);
	}

	public Trigger risingEdge(String key) {
		return new Trigger(
				new BooleanSupplier() {
					private Boolean previous = null;

					@Override
					public boolean getAsBoolean() {
						boolean current = Trigger.this.getAsBoolean();
						boolean rising = previous != null && current && !previous;
						previous = current;
						return rising;
					}
				}, key);
	}

	public Trigger fallingEdge(String key) {
		return new Trigger(
				new BooleanSupplier() {
					private Boolean previous = null;

					@Override
					public boolean getAsBoolean() {
						boolean current = Trigger.this.getAsBoolean();
						boolean falling = previous != null && !current && previous;
						previous = current;
						return falling;
					}
				}, key);
	}
}
