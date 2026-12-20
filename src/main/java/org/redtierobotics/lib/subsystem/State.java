package org.redtierobotics.lib.subsystem;

public abstract class State<S extends Subsystem> {
	public S subsystem;

	public State(S subsystem) {
		this.subsystem = subsystem;
	}

	public void onEnter() {}

	public void periodic() {}

	public void onExit() {}

	S getSubsystem() {
		return subsystem;
	}

	public void apply() {
		SubsystemManager.getInstance().transition(this);
	}
}
