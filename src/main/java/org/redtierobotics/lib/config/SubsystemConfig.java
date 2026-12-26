package org.redtierobotics.lib.config;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import org.wpilib.math.system.DCMotor;

/**
 * What all motor subsystems have in common. {@link MechanismConfigs} adds what depends on the kind
 * of mechanism.
 */
public record SubsystemConfig(
		String name,
		MotorConfig leader,
		List<FollowerConfig> followers,
		UnitBasis units,
		List<SubstateConfig> substates,
		Optional<PreviewConfig> preview) {
	/** A motor that copies the leader. It uses the leader's settings instead of its own. */
	public record FollowerConfig(MotorConfig motor, MotorAlignmentValue alignment) {
		public FollowerConfig {
			Objects.requireNonNull(motor, "motor");
			Objects.requireNonNull(alignment, "alignment");
		}
	}

	public SubsystemConfig {
		Objects.requireNonNull(name, "name");
		Objects.requireNonNull(leader, "leader");
		followers = List.copyOf(followers);
		Objects.requireNonNull(units, "units");
		substates = List.copyOf(substates);
		Objects.requireNonNull(preview, "preview");

		for (FollowerConfig follower : followers) {
			if (!follower.motor().canBus().getName().equals(leader.canBus().getName())) {
				throw new IllegalArgumentException(
						name
								+ ": "
								+ follower.motor().name()
								+ " can't follow "
								+ leader.name()
								+ " on another CAN bus");
			}
		}

		Set<String> names = new HashSet<>();
		for (SubstateConfig substate : substates) {
			if (!names.add(substate.name())) {
				throw new IllegalArgumentException(name + " has two substates named " + substate.name());
			}
		}
	}

	/** A subsystem with one motor, measured in rotations, without substates. */
	public static SubsystemConfig of(String name, MotorConfig leader) {
		return new SubsystemConfig(name, leader, List.of(), UnitBasis.ROT, List.of(), Optional.empty());
	}

	/** Adds a follower. */
	public SubsystemConfig withFollower(MotorConfig motor, MotorAlignmentValue alignment) {
		List<FollowerConfig> all = new ArrayList<>(followers);
		all.add(new FollowerConfig(motor, alignment));
		return new SubsystemConfig(name, leader, all, units, substates, preview);
	}

	public SubsystemConfig withUnits(UnitBasis units) {
		return new SubsystemConfig(name, leader, followers, units, substates, preview);
	}

	/** Replaces the substates. */
	public SubsystemConfig withSubstates(SubstateConfig... substates) {
		return new SubsystemConfig(name, leader, followers, units, List.of(substates), preview);
	}

	public SubsystemConfig withPreview(PreviewConfig preview) {
		return new SubsystemConfig(name, leader, followers, units, substates, Optional.of(preview));
	}

	/** All motors on one gearbox for the simulation, as if they had the leader's model. */
	DCMotor gearbox() {
		return leader.model().getGearbox(1 + followers.size());
	}
}
