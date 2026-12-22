package org.redtierobotics.lib.subsystem;

import org.redtierobotics.lib.io.IMotor;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.wpilib.units.Measure;

public class TalonFxSubsystem implements Subsystem {
	public record ControlModeState(ControlMode mode, Measure<?> value) implements State<TalonFxSubsystem> {
		public void onEnter(TalonFxSubsystem subsystem) {
			subsystem.motor.setControl(mode, value);
		}
	}

	public final String key;
	public final IMotor motor;

	public TalonFxSubsystem(String key, IMotor motor) {
		this.key = key;
		this.motor = motor;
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
 