package org.redtierobotics.lib.config;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.redtierobotics.lib.io.IMotor;
import org.redtierobotics.lib.io.ITalonFXWithFollowers.TalonFXFollower;
import org.redtierobotics.lib.sim.ElevatorSimulation;
import org.redtierobotics.lib.sim.FlywheelSimulation;
import org.redtierobotics.lib.sim.Simulation;
import org.redtierobotics.lib.sim.SingleJointedArmSimulation;
import org.redtierobotics.lib.subsystem.TalonFxSubsystem;
import org.redtierobotics.lib.util.CtreUtil;
import org.wpilib.framework.RobotBase;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;

/** Everything about a motor subsystem, by the kind of mechanism it moves. */
public class MechanismConfigs {
	public sealed interface MechanismConfig {
		SubsystemConfig subsystem();

		/** Creates the simulation, with the mechanism at its lowest position. */
		Simulation getSim();

		/** What turns a height into an angle, or null if the mechanism only rotates. */
		default Distance sprocketRadius() {
			return null;
		}

		/**
		 * Creates the subsystem: applies the settings to its motors, and creates its substates. Call
		 * this once for each config, since it creates the motors.
		 */
		default TalonFxSubsystem createSubsystem() {
			SubsystemConfig config = subsystem();
			config.units().validateFor(config.name(), sprocketRadius());

			TalonFX leader = createMotor(config.leader(), config.leader());
			TalonFXFollower[] followers =
					config.followers().stream()
							.map(
									follower ->
											new TalonFXFollower(
													createMotor(follower.motor(), config.leader()),
													follower.alignment(),
													follower.motor().name()))
							.toArray(TalonFXFollower[]::new);

			TalonFxSubsystem subsystem =
					new TalonFxSubsystem(
							config.name(), IMotor.getTalonFxIo(leader, config.name(), getSim(), followers));

			for (SubstateConfig substate : config.substates()) {
				subsystem.addSubstate(
						substate.name(), substate.create(subsystem, config.units(), sprocketRadius()));
			}

			return subsystem;
		}
	}

	private static TalonFX createMotor(MotorConfig motor, MotorConfig leader) {
		TalonFX talonFx = motor.createTalonFX();

		if (RobotBase.isSimulation()) {
			// The simulated mechanism moves up when the leader turns in its positive direction
			TalonFXSimState sim = talonFx.getSimState();
			sim.Orientation =
					leader.settings().MotorOutput.Inverted == InvertedValue.Clockwise_Positive
							? ChassisReference.Clockwise_Positive
							: ChassisReference.CounterClockwise_Positive;
			sim.setMotorType(motor.model().simType);
		}

		CtreUtil.applyConfiguration(talonFx, leader.settings());
		return talonFx;
	}

	public static record ElevatorConfig(
			SubsystemConfig subsystem,
			Distance sprocketRadius,
			Distance minHeight,
			Distance maxHeight,
			Mass carriageMass)
			implements MechanismConfig {
		@Override
		public ElevatorSimulation getSim() {
			return new ElevatorSimulation(
					subsystem.leader().gearRatio(),
					carriageMass,
					sprocketRadius,
					minHeight,
					maxHeight,
					minHeight,
					subsystem.gearbox(),
					0.0,
					0.0);
		}
	}

	/**
	 * @param cogDistance from the pivot to the center of gravity
	 */
	public static record ArmConfig(
			SubsystemConfig subsystem,
			Angle minAngle,
			Angle maxAngle,
			Distance cogDistance,
			MomentOfInertia moi)
			implements MechanismConfig {
		@Override
		public SingleJointedArmSimulation getSim() {
			return new SingleJointedArmSimulation(
					subsystem.leader().gearRatio(),
					moi,
					cogDistance,
					minAngle,
					maxAngle,
					minAngle,
					subsystem.gearbox(),
					0.0,
					0.0);
		}
	}

	public static record RollerConfig(SubsystemConfig subsystem, MomentOfInertia moi)
			implements MechanismConfig {
		@Override
		public FlywheelSimulation getSim() {
			return new FlywheelSimulation(subsystem.leader().gearRatio(), moi, subsystem.gearbox(), 0.0);
		}
	}
}
