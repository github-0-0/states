package org.redtierobotics.lib.config;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Value;
import static org.wpilib.units.Units.Volts;

import java.util.Objects;
import java.util.function.Function;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.lib.io.IMotor.ControlOptions;
import org.redtierobotics.lib.subsystem.TalonFxSubsystem;
import org.redtierobotics.lib.subsystem.statemachine.State;
import org.wpilib.units.Measure;
import org.wpilib.units.measure.Distance;

/** A substate of a motor subsystem: a control mode with a setpoint, or custom code. */
public sealed interface SubstateConfig {
	String name();

	/**
	 * @param sprocketRadius see {@link UnitBasis#toAngle}
	 */
	State create(TalonFxSubsystem subsystem, UnitBasis units, Distance sprocketRadius);

	/**
	 * @param setpoint in the subsystem's unit basis for positions and velocities, volts or amps for
	 *     those modes, and -1 to 1 for a duty cycle
	 */
	static Control of(String name, ControlMode mode, double setpoint) {
		return new Control(name, mode, setpoint, ControlOptions.DEFAULT);
	}

	/** The motor coasts or brakes, as chosen in its settings. */
	static Control neutral(String name) {
		return of(name, ControlMode.NEUTRAL, 0);
	}

	/** A substate from robot code, for example {@code custom("Wiggle", WiggleState::new)}. */
	static Custom custom(String name, Function<TalonFxSubsystem, State> factory) {
		return new Custom(name, factory);
	}

	record Control(String name, ControlMode mode, double setpoint, ControlOptions options)
			implements SubstateConfig {
		public Control {
			Objects.requireNonNull(name, "name");
			Objects.requireNonNull(mode, "mode");
			Objects.requireNonNull(options, "options");
		}

		/** Only affects duty cycle and voltage modes. The current modes always use FOC. */
		public Control withFoc(boolean foc) {
			return withOptions(new ControlOptions(foc, options.feedforward(), options.slot()));
		}

		/** Volts for the voltage modes, amps for the current modes. */
		public Control withFeedforward(double feedforward) {
			return withOptions(new ControlOptions(options.foc(), feedforward, options.slot()));
		}

		/** The gain slot, from 0 to 2. */
		public Control withSlot(int slot) {
			return withOptions(new ControlOptions(options.foc(), options.feedforward(), slot));
		}

		private Control withOptions(ControlOptions options) {
			return new Control(name, mode, setpoint, options);
		}

		@Override
		public State create(TalonFxSubsystem subsystem, UnitBasis units, Distance sprocketRadius) {
			return subsystem.getControlModeState(mode, measure(units, sprocketRadius), options, name);
		}

		private Measure<?> measure(UnitBasis units, Distance sprocketRadius) {
			return switch (mode) {
				case NEUTRAL, DUTY_CYCLE -> Value.of(setpoint);
				case VOLTAGE -> Volts.of(setpoint);
				case CURRENT -> Amps.of(setpoint);
				case POSITION_VOLTAGE,
						POSITION_VOLTAGE_TRAPEZOIDAL,
						POSITION_VOLTAGE_EXPONENTIAL,
						POSITION_CURRENT,
						POSITION_CURRENT_TRAPEZOIDAL,
						POSITION_CURRENT_EXPONENTIAL ->
						units.toAngle(setpoint, sprocketRadius);
				case VELOCITY_VOLTAGE,
						VELOCITY_VOLTAGE_TRAPEZOIDAL,
						VELOCITY_CURRENT,
						VELOCITY_CURRENT_TRAPEZOIDAL ->
						units.toVelocity(setpoint, sprocketRadius);
			};
		}
	}

	record Custom(String name, Function<TalonFxSubsystem, State> factory) implements SubstateConfig {
		public Custom {
			Objects.requireNonNull(name, "name");
			Objects.requireNonNull(factory, "factory");
		}

		@Override
		public State create(TalonFxSubsystem subsystem, UnitBasis units, Distance sprocketRadius) {
			return factory.apply(subsystem);
		}
	}
}
