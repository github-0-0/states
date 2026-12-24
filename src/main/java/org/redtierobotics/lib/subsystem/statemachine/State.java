package org.redtierobotics.lib.subsystem.statemachine;

import org.redtierobotics.lib.subsystem.Subsystem;

public interface State<S extends Subsystem> {
	S getSubsystem();

	String getName();

	default void onEnter(S subsystem) {}

	default void periodic(S subsystem) {}

	default void onExit(S subsystem) {}
}