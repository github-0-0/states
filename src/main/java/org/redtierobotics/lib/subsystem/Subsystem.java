package org.redtierobotics.lib.subsystem;

public interface Subsystem {
	String getKey();

	default void periodic() {}

	void log();
}
