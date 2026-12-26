package org.redtierobotics.robot2027.mechanisms;

import static org.wpilib.units.Units.PoundSquareInches;

import org.redtierobotics.lib.config.MechanismConfigs.RollerConfig;
import org.redtierobotics.lib.config.MotorConfig.MotorModel;
import org.redtierobotics.lib.config.SubstateConfig;
import org.redtierobotics.lib.config.SubsystemConfig;
import org.redtierobotics.lib.config.UnitBasis;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.robot2027.Ports;

/** The roller that pulls pieces in from the floor. */
public final class IntakeRoller {
	public static final RollerConfig CONFIG =
			new RollerConfig(
					SubsystemConfig.of(
									"IntakeRoller",
									Ports.INTAKE_ROLLER.motor(
											"IntakeRoller", MotorModel.KRAKEN_X44, MotorDefaults.rollerConfig(1, 0.3)))
							.withUnits(UnitBasis.ROT)
							.withSubstates(
									SubstateConfig.neutral("Off"),
									SubstateConfig.of("Stop", ControlMode.VELOCITY_VOLTAGE, 0),
									SubstateConfig.of("Intake", ControlMode.VELOCITY_VOLTAGE, 20)),
					PoundSquareInches.of(0.5));

	private IntakeRoller() {}
}
