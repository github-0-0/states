package org.redtierobotics.lib.io;

import com.ctre.phoenix6.hardware.TalonFX;
import org.redtierobotics.lib.io.ITalonFXWithFollowers.TalonFXFollower;
import org.redtierobotics.lib.sim.Simulation;
import org.wpilib.framework.RobotBase;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.CurrentUnit;
import org.wpilib.units.DimensionlessUnit;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.units.VoltageUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface IMotor {
	public static enum ControlMode {
		NEUTRAL(DimensionlessUnit.class),
		DUTY_CYCLE(DimensionlessUnit.class),
		VOLTAGE(VoltageUnit.class),
		CURRENT(CurrentUnit.class),
		POSITION_VOLTAGE(AngleUnit.class),
		POSITION_VOLTAGE_TRAPEZOIDAL(AngleUnit.class),
		POSITION_VOLTAGE_EXPONENTIAL(AngleUnit.class),
		POSITION_CURRENT(AngleUnit.class),
		POSITION_CURRENT_TRAPEZOIDAL(AngleUnit.class),
		POSITION_CURRENT_EXPONENTIAL(AngleUnit.class),
		VELOCITY_VOLTAGE(AngularVelocityUnit.class),
		VELOCITY_VOLTAGE_TRAPEZOIDAL(AngularVelocityUnit.class),
		VELOCITY_CURRENT(AngularVelocityUnit.class),
		VELOCITY_CURRENT_TRAPEZOIDAL(AngularVelocityUnit.class);

		public final Class<? extends Unit> unit;

		private ControlMode(Class<? extends Unit> unit) {
			this.unit = unit;
		}
	}

	public static enum RunMode {
		VOLTAGE,
		VOLTAGE_TRAPEZOIDAL,
		VOLTAGE_EXPONENTIAL,

		CURRENT,
		CURRENT_TRAPEZOIDAL,
		CURRENT_EXPONENTIAL
	}

	/**
	 * What a control mode needs besides its setpoint.
	 *
	 * @param foc whether the duty cycle and voltage modes use FOC. The current modes always do.
	 * @param feedforward volts for the voltage modes, amps for the current modes. Only the position
	 *     and velocity modes use it.
	 * @param slot the gain slot, from 0 to 2
	 */
	public record ControlOptions(boolean foc, double feedforward, int slot) {
		public static final ControlOptions DEFAULT = new ControlOptions(true, 0, 0);

		public ControlOptions {
			if (slot < 0 || slot > 2) {
				throw new IllegalArgumentException("There is no gain slot " + slot);
			}
		}
	}

	/** Like {@link #setControl(ControlMode, Measure)}, after replacing all options. */
	default void setControl(ControlMode mode, Measure<?> value, ControlOptions options) {
		setControlOptions(options);
		setControl(mode, value);
	}

	/** Replaces the options, including earlier feedforwards. They apply from the next request on. */
	void setControlOptions(ControlOptions options);

	default void setControl(ControlMode mode, Measure<?> value) {
		if (value.baseUnit().getClass().equals(mode.unit)) {
			switch (mode) {
				case CURRENT:
					setCurrent((Current) value);
					break;
				case DUTY_CYCLE:
					setDutyCycle(value.baseUnitMagnitude());
					break;
				case NEUTRAL:
					setNeutral();
					break;
				case POSITION_CURRENT:
					setRunMode(RunMode.CURRENT);
					setPosition((Angle) value);
					break;
				case POSITION_CURRENT_EXPONENTIAL:
					setRunMode(RunMode.CURRENT_EXPONENTIAL);
					setPosition((Angle) value);
					break;
				case POSITION_CURRENT_TRAPEZOIDAL:
					setRunMode(RunMode.CURRENT_TRAPEZOIDAL);
					setPosition((Angle) value);
					break;
				case POSITION_VOLTAGE:
					setRunMode(RunMode.VOLTAGE);
					setPosition((Angle) value);
					break;
				case POSITION_VOLTAGE_EXPONENTIAL:
					setRunMode(RunMode.VOLTAGE_EXPONENTIAL);
					setPosition((Angle) value);
					break;
				case POSITION_VOLTAGE_TRAPEZOIDAL:
					setRunMode(RunMode.VOLTAGE_TRAPEZOIDAL);
					setPosition((Angle) value);
					break;
				case VELOCITY_CURRENT:
					setRunMode(RunMode.CURRENT);
					setVelocity((AngularVelocity) value);
					break;
				case VELOCITY_CURRENT_TRAPEZOIDAL:
					setRunMode(RunMode.CURRENT_TRAPEZOIDAL);
					setVelocity((AngularVelocity) value);
					break;
				case VELOCITY_VOLTAGE:
					setRunMode(RunMode.VOLTAGE);
					setVelocity((AngularVelocity) value);
					break;
				case VELOCITY_VOLTAGE_TRAPEZOIDAL:
					setRunMode(RunMode.VOLTAGE_TRAPEZOIDAL);
					setVelocity((AngularVelocity) value);
					break;
				case VOLTAGE:
					setVoltage((Voltage) value);
					break;
			}
		} else {
			throw new IllegalArgumentException("Units do not match");
		}
	}

	void setRunMode(RunMode mode);

	void setNeutral();

	void setDutyCycle(double dutyCycle);

	void setVoltage(Voltage voltage);

	void setPosition(Angle position);

	void setVelocity(AngularVelocity velocity);

	void setCurrent(Current current);

	void addPositionFeedforward(Current feedforward);

	void addVelocityFeedforward(Current feedforward);

	void addPositionFeedforward(Voltage feedforward);

	void addVelocityFeedforward(Voltage feedforward);

	Angle getPosition();

	AngularVelocity getVelocity();

	Current getCurrent();

	boolean positionIsNear(Angle eps);

	boolean velocityIsNear(AngularVelocity eps);

	void reset(Angle position);

	void log();

	public static IMotor getTalonFxIo(
			TalonFX motor, String key, Simulation sim, TalonFXFollower... followers) {
		return followers.length == 0
				? RobotBase.isReal() ? new ITalonFX(motor, key) : new ISimTalonFX(motor, sim, key)
				: RobotBase.isReal()
						? new ITalonFXWithFollowers(motor, key, followers)
						: new ISimTalonFXWithFollowers(motor, sim, key, followers);
	}
}
