package org.redtierobotics.lib.config;

/**
 * How a subsystem moves in the editor's 3D preview. The robot does not use this.
 *
 * @param part the name of the part in the robot model
 * @param scale meters or degrees for one unit, if the motion differs from the unit basis
 * @param offset where the part is at position 0
 */
public record PreviewConfig(String part, Motion motion, Axis axis, double scale, double offset) {
	public enum Motion {
		LINEAR,
		ROTATIONAL
	}

	public enum Axis {
		X,
		Y,
		Z
	}
}
