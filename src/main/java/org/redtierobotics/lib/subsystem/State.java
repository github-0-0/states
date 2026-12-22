package org.redtierobotics.lib.subsystem;

public interface State<S extends Subsystem> {
	S getSubsystem();

	default void onEnter(S subsystem) {}

	default void periodic(S subsystem) {}

	default void onExit(S subsystem) {}
}