package org.redtierobotics.lib.subsystem;

public interface Subsystem {
	State<? extends Subsystem> getDefaultState();

	void log();
}
