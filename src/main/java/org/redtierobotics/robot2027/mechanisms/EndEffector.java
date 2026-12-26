package org.redtierobotics.robot2027.mechanisms;

import static org.wpilib.units.Units.PoundSquareInches;

import org.redtierobotics.lib.config.MechanismConfigs.RollerConfig;
import org.redtierobotics.lib.config.MotorConfig.MotorModel;
import org.redtierobotics.lib.config.SubstateConfig;
import org.redtierobotics.lib.config.SubsystemConfig;
import org.redtierobotics.lib.config.UnitBasis;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.robot2027.Ports;

/** The roller that grabs, holds and ejects a piece. */
public final class EndEffector {
	public static final RollerConfig CONFIG =
			new RollerConfig(
					SubsystemConfig.of(
									"EndEffector",
									Ports.END_EFFECTOR.motor(
											"EndEffector", MotorModel.KRAKEN_X44, MotorDefaults.rollerConfig(2.5, 1.0)))
							.withUnits(UnitBasis.ROT)
							.withSubstates(
									SubstateConfig.neutral("Off"),
									SubstateConfig.of("Stop", ControlMode.VELOCITY_VOLTAGE, 0),
									SubstateConfig.of("Grab", ControlMode.VELOCITY_VOLTAGE, 5),
									SubstateConfig.of("Eject", ControlMode.VELOCITY_VOLTAGE, -5)),
					PoundSquareInches.of(0.05));

	private EndEffector() {}
}
