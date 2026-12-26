package org.redtierobotics.robot2027.mechanisms;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Radians;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.redtierobotics.lib.config.MechanismConfigs.ElevatorConfig;
import org.redtierobotics.lib.config.MotorConfig.MotorModel;
import org.redtierobotics.lib.config.SubstateConfig;
import org.redtierobotics.lib.config.SubsystemConfig;
import org.redtierobotics.lib.config.UnitBasis;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.robot2027.Ports;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/** The elevator that carries the arm. */
public final class Elevator {
	public static final ElevatorConfig CONFIG =
			new ElevatorConfig(
					SubsystemConfig.of(
									"Elevator",
									Ports.ELEVATOR_LEFT.motor(
											"Left",
											MotorModel.KRAKEN_X60,
											MotorDefaults.positionConfig(5)
													.withSlot0(
															new Slot0Configs()
																	.withKP(10.0)
																	.withKD(0.1)
																	.withKG(0.3)
																	.withGravityType(GravityTypeValue.Elevator_Static))))
							.withFollower(
									Ports.ELEVATOR_RIGHT.motor(
											"Right", MotorModel.KRAKEN_X60, new TalonFXConfiguration()),
									MotorAlignmentValue.Opposed)
							.withUnits(UnitBasis.IN)
							.withSubstates(
									SubstateConfig.neutral("Off"),
									position("Home", 0),
									position("Grab", 24),
									position("Intake", 26),
									position("PreScore", 60),
									position("Score", 55)),
					Inches.of(1),
					Inches.of(0),
					Inches.of(60),
					Pounds.of(10));

	/** Converts an elevator height to the sprocket angle that the motor is controlled with. */
	public static Angle toAngle(Distance height) {
		return Radians.of(height.in(Meters) / CONFIG.sprocketRadius().in(Meters));
	}

	/** Converts a sprocket angle back to an elevator height. */
	public static Distance toHeight(Angle angle) {
		return Meters.of(angle.in(Radians) * CONFIG.sprocketRadius().in(Meters));
	}

	private static SubstateConfig position(String name, double inches) {
		return SubstateConfig.of(name, ControlMode.POSITION_VOLTAGE_TRAPEZOIDAL, inches);
	}

	private Elevator() {}
}
