package org.redtierobotics.robot2027.mechanisms;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.PoundSquareInches;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.GravityTypeValue;
import org.redtierobotics.lib.config.MechanismConfigs.ArmConfig;
import org.redtierobotics.lib.config.MotorConfig.MotorModel;
import org.redtierobotics.lib.config.SubstateConfig;
import org.redtierobotics.lib.config.SubsystemConfig;
import org.redtierobotics.lib.config.UnitBasis;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.robot2027.Ports;

/** The arm that carries the end effector. */
public final class Arm {
	public static final ArmConfig CONFIG =
			new ArmConfig(
					SubsystemConfig.of(
									"Arm",
									Ports.ARM.motor(
											"Arm",
											MotorModel.KRAKEN_X60,
											MotorDefaults.positionConfig(50)
													.withSlot0(
															new Slot0Configs()
																	.withKP(20.0)
																	.withKG(0.1)
																	.withGravityType(GravityTypeValue.Arm_Cosine))))
							.withUnits(UnitBasis.DEG)
							.withSubstates(
									SubstateConfig.neutral("Off"),
									position("Home", 0),
									position("Down", -180),
									position("PreScore", 45),
									position("Score", 60)),
					Degrees.of(-180),
					Degrees.of(180),
					Inches.of(12),
					PoundSquareInches.of(100));

	private static SubstateConfig position(String name, double degrees) {
		return SubstateConfig.of(name, ControlMode.POSITION_VOLTAGE_TRAPEZOIDAL, degrees);
	}

	private Arm() {}
}
