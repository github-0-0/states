package org.redtierobotics.lib.config;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

/** The units of a subsystem's position and velocity setpoints. */
public enum UnitBasis {
	/** Meters, and meters per second. */
	M(true, 1, 1),
	/** Centimeters, and centimeters per second. */
	CM(true, 0.01, 0.01),
	/** Inches, and inches per second. */
	IN(true, 0.0254, 0.0254),
	/** Rotations, and rotations per second. */
	ROT(false, 1, 1),
	/** Rotations, and rotations per minute. */
	ROT_RPM(false, 1, 1 / 60.0),
	/** Degrees, and degrees per second. */
	DEG(false, 1 / 360.0, 1 / 360.0);

	private final boolean linear;
	// In meters or rotations, and per second
	private final double positionSize;
	private final double velocitySize;

	UnitBasis(boolean linear, double positionSize, double velocitySize) {
		this.linear = linear;
		this.positionSize = positionSize;
		this.velocitySize = velocitySize;
	}

	/**
	 * Converts a position to the mechanism angle that the motor is controlled with.
	 *
	 * @param sprocketRadius what turns a height into an angle, or null if the mechanism only rotates
	 */
	public Angle toAngle(double position, Distance sprocketRadius) {
		return linear
				? Radians.of(position * positionSize / radiusInMeters(sprocketRadius))
				: Rotations.of(position * positionSize);
	}

	/** Like {@link #toAngle}, for a velocity. */
	public AngularVelocity toVelocity(double velocity, Distance sprocketRadius) {
		return linear
				? RadiansPerSecond.of(velocity * velocitySize / radiusInMeters(sprocketRadius))
				: RotationsPerSecond.of(velocity * velocitySize);
	}

	/** Checks that a mechanism can use these units. */
	void validateFor(String subsystem, Distance sprocketRadius) {
		if (linear && sprocketRadius == null) {
			throw new IllegalArgumentException(
					subsystem + " only rotates, so it can't use the unit basis " + this);
		}
	}

	private double radiusInMeters(Distance sprocketRadius) {
		if (sprocketRadius == null) {
			throw new IllegalArgumentException(this + " needs a sprocket radius");
		}
		return sprocketRadius.in(Meters);
	}
}
