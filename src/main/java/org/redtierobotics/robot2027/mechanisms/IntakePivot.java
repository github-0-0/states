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

/** Swings the intake down to the floor and back up. */
public final class IntakePivot {
	public static final ArmConfig CONFIG =
			new ArmConfig(
					SubsystemConfig.of(
									"IntakePivot",
									Ports.INTAKE_PIVOT.motor(
											"IntakePivot",
											MotorModel.KRAKEN_X60,
											MotorDefaults.positionConfig(50)
													.withSlot0(
															new Slot0Configs()
																	.withKP(20.0)
																	.withKD(1.0)
																	.withGravityType(GravityTypeValue.Arm_Cosine))))
							.withUnits(UnitBasis.DEG)
							.withSubstates(
									SubstateConfig.neutral("Off"),
									SubstateConfig.of("Home", ControlMode.POSITION_VOLTAGE, 110),
									SubstateConfig.of("Down", ControlMode.POSITION_VOLTAGE, 0)),
					Degrees.of(-180),
					Degrees.of(180),
					Inches.of(6),
					PoundSquareInches.of(100));

	private IntakePivot() {}
}
