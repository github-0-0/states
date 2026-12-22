package org.redtierobotics.lib;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;

public class Trigger implements BooleanSupplier {
	private final BooleanSupplier condition;

	public Trigger(BooleanSupplier condition) {
		this.condition = Objects.requireNonNull(condition);
	}

	@Override
	public boolean getAsBoolean() {
		return condition.getAsBoolean();
	}

	public Trigger and(BooleanSupplier other) {
		return new Trigger(() -> getAsBoolean() && other.getAsBoolean());
	}

	public Trigger or(BooleanSupplier other) {
		return new Trigger(() -> getAsBoolean() || other.getAsBoolean());
	}

	public Trigger negate() {
		return new Trigger(() -> !getAsBoolean());
	}

	public Trigger debounce(Time duration) {
		return debounce(duration, Debouncer.DebounceType.RISING);
	}

	public Trigger debounce(Time duration, Debouncer.DebounceType type) {
		var debouncer = new Debouncer(duration.in(Seconds), type);
		return new Trigger(() -> debouncer.calculate(getAsBoolean()));
	}

	public Trigger risingEdge() {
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
				});
	}

	public Trigger fallingEdge() {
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
				});
	}

	public Trigger multiPress(int pressCount, Time duration) {
		if (duration.baseUnitMagnitude() <= 0) {
			return new Trigger(() -> false);
		}

		if (pressCount <= 0) {
			return new Trigger(() -> true);
		}

		double durationSeconds = duration.in(Seconds);

		return new Trigger(
				new BooleanSupplier() {
					private final Deque<Double> timestamps = new ArrayDeque<>();
					private boolean previous = false;

					@Override
					public boolean getAsBoolean() {
						boolean current = Trigger.this.getAsBoolean();

						if (current && !previous) {
							timestamps.addLast(Timer.getTimestamp());
						}

						previous = current;

						double now = Timer.getTimestamp();

						while (!timestamps.isEmpty() && now - timestamps.peekFirst() > durationSeconds) {
							timestamps.removeFirst();
						}

						return timestamps.size() >= pressCount;
					}
				});
	}
}
