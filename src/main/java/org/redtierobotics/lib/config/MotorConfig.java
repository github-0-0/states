package org.redtierobotics.lib.config;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import java.util.Objects;
import java.util.function.IntFunction;
import org.wpilib.math.system.DCMotor;

/**
 * A motor and its settings.
 *
 * @param settings direction, neutral mode, gear ratio (Feedback.SensorToMechanismRatio), motion
 *     profile, gains and current limits. Whatever is not set keeps Phoenix's default.
 */
public record MotorConfig(
		String name, MotorModel model, int id, CANBus canBus, TalonFXConfiguration settings) {
	public enum MotorModel {
		KRAKEN_X60(MotorType.KrakenX60, DCMotor::getKrakenX60),
		KRAKEN_X44(MotorType.KrakenX44, DCMotor::getKrakenX44);

		final MotorType simType;
		private final IntFunction<DCMotor> gearbox;

		MotorModel(MotorType simType, IntFunction<DCMotor> gearbox) {
			this.simType = simType;
			this.gearbox = gearbox;
		}

		/** This many motors of this model on one gearbox, for the simulation. */
		public DCMotor getGearbox(int motors) {
			return gearbox.apply(motors);
		}
	}

	public MotorConfig {
		Objects.requireNonNull(name, "name");
		Objects.requireNonNull(model, "model");
		Objects.requireNonNull(canBus, "canBus");
		Objects.requireNonNull(settings, "settings");
	}

	/** Motor rotations for one rotation of the mechanism. */
	public double gearRatio() {
		return settings.Feedback.SensorToMechanismRatio;
	}

	TalonFX createTalonFX() {
		return new TalonFX(id, canBus);
	}
}
