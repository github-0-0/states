package org.redtierobotics.lib.subsystem.statemachine;

import org.redtierobotics.lib.subsystem.Subsystem;

public interface State {
	Subsystem getSubsystem();

	String getName();

	default void onEnter(Subsystem subsystem) {}

	default void periodic(Subsystem subsystem) {}

	default void onExit(Subsystem subsystem) {}
}