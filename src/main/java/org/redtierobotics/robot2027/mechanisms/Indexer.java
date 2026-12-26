package org.redtierobotics.robot2027.mechanisms;

import static org.wpilib.units.Units.PoundSquareInches;

import org.redtierobotics.lib.config.MechanismConfigs.RollerConfig;
import org.redtierobotics.lib.config.MotorConfig.MotorModel;
import org.redtierobotics.lib.config.SubstateConfig;
import org.redtierobotics.lib.config.SubsystemConfig;
import org.redtierobotics.lib.config.UnitBasis;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.robot2027.Ports;

/** The roller that moves a piece to where the arm grabs it. */
public final class Indexer {
	public static final RollerConfig CONFIG =
			new RollerConfig(
					SubsystemConfig.of(
									"Indexer",
									Ports.INDEXER.motor(
											"Indexer", MotorModel.KRAKEN_X44, MotorDefaults.rollerConfig(1, 0.1)))
							.withUnits(UnitBasis.ROT)
							.withSubstates(
									SubstateConfig.neutral("Off"),
									SubstateConfig.of("Stop", ControlMode.VELOCITY_VOLTAGE, 0),
									SubstateConfig.of("Index", ControlMode.VELOCITY_VOLTAGE, 10)),
					PoundSquareInches.of(0.5));

	private Indexer() {}
}
