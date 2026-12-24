package org.redtierobotics.lib.subsystem;

import org.redtierobotics.lib.io.IMotor;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.lib.subsystem.statemachine.State;
import org.wpilib.units.Measure;

public class TalonFxSubsystem implements Subsystem {
	public record ControlModeState(TalonFxSubsystem subsystem, ControlMode mode, Measure<?> value, String name)
			implements State<TalonFxSubsystem> {
		@Override
		public TalonFxSubsystem getSubsystem() {
			return subsystem;
		}

		@Override
		public void onEnter(TalonFxSubsystem subsystem) {
			subsystem.motor.setControl(mode, value);
		}

		@Override
		public String getName() {
			return name;
		}
	}

	public final String key;
	public final IMotor motor;

	public TalonFxSubsystem(String key, IMotor motor) {
		this.key = key;
		this.motor = motor;
	}

	public State<TalonFxSubsystem> getControlModeState(ControlMode mode, Measure<?> value, String name) {
		return new ControlModeState(this, mode, value, name);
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