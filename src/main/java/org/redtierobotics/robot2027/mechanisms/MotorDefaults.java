package org.redtierobotics.robot2027.mechanisms;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.signals.InvertedValue;

/** Motor settings that several mechanisms share. */
final class MotorDefaults {
	static TalonFXConfiguration rollerConfig(double gearRatio, double kP) {
		return baseConfig(gearRatio)
				.withSlot0(new Slot0Configs().withKP(kP))
				.withMotorOutput(
						new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive));
	}

	static TalonFXConfiguration positionConfig(double gearRatio) {
		return baseConfig(gearRatio)
				.withMotionMagic(
						new MotionMagicConfigs()
								.withMotionMagicAcceleration(gearRatio * 5)
								.withMotionMagicCruiseVelocity(gearRatio * 2)
								.withMotionMagicJerk(gearRatio * 10));
	}

	static TalonFXConfiguration baseConfig(double gearRatio) {
		return new TalonFXConfiguration()
				.withCurrentLimits(
						new CurrentLimitsConfigs()
								.withStatorCurrentLimit(40)
								.withSupplyCurrentLimit(30)
								.withStatorCurrentLimitEnable(true)
								.withSupplyCurrentLimitEnable(true))
				.withVoltage(
						new VoltageConfigs().withPeakForwardVoltage(12.0).withPeakReverseVoltage(-12.0))
				.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(gearRatio));
	}

	private MotorDefaults() {}
}
