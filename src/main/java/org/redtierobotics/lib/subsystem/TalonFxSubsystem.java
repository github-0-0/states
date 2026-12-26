package org.redtierobotics.lib.subsystem;

import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.Map;
import java.util.Set;
import org.redtierobotics.lib.io.IMotor;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.lib.io.IMotor.ControlOptions;
import org.redtierobotics.lib.subsystem.statemachine.State;
import org.wpilib.units.Measure;

public class TalonFxSubsystem implements Subsystem {
	public record ControlModeState(
			TalonFxSubsystem subsystem,
			ControlMode mode,
			Measure<?> value,
			ControlOptions options,
			String name)
			implements State {
		@Override
		public TalonFxSubsystem getSubsystem() {
			return subsystem;
		}

		@Override
		public void onEnter(Subsystem subsystem) {
			((TalonFxSubsystem) subsystem).motor.setControl(mode, value, options);
		}

		@Override
		public String getName() {
			return name;
		}
	}

	public final String key;
	public final IMotor motor;
	private final Map<String, State> substates = new LinkedHashMap<>();

	public TalonFxSubsystem(String key, IMotor motor) {
		this.key = key;
		this.motor = motor;
	}

	public State getControlModeState(ControlMode mode, Measure<?> value, String name) {
		return getControlModeState(mode, value, ControlOptions.DEFAULT, name);
	}

	public State getControlModeState(
			ControlMode mode, Measure<?> value, ControlOptions options, String name) {
		return new ControlModeState(this, mode, value, options, name);
	}

	/** Adds a substate that {@link #getSubstate} and {@link #getSubstates} return. */
	public void addSubstate(String name, State substate) {
		if (substates.putIfAbsent(name, substate) != null) {
			throw new IllegalArgumentException(key + " already has a substate named " + name);
		}
	}

	/** The substate with this name in the config. */
	public State getSubstate(String name) {
		State substate = substates.get(name);
		if (substate == null) {
			throw new IllegalArgumentException(
					key + " has no substate named " + name + ", only " + substates.keySet());
		}
		return substate;
	}

	/** All substates of the config, to register the subsystem with a state machine. */
	public Set<State> getSubstates() {
		return new LinkedHashSet<>(substates.values());
	}

	@Override
	public void log() {
		motor.log();
	}

	@Override
	public String getKey() {
		return key;
	}
}