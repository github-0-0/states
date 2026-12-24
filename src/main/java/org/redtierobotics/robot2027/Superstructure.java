package org.redtierobotics.robot2027;

import static org.wpilib.units.Units.Degrees;

import java.util.Set;

import org.redtierobotics.lib.Trigger;
import org.redtierobotics.lib.io.ITalonFX;
import org.redtierobotics.lib.io.IMotor.ControlMode;
import org.redtierobotics.lib.subsystem.TalonFxSubsystem;
import org.redtierobotics.lib.subsystem.statemachine.SmBuilder;
import org.redtierobotics.lib.subsystem.statemachine.StateMachine;
import org.redtierobotics.lib.subsystem.statemachine.Substates;

public class Superstructure {
    public StateMachine sm;

    Superstructure() {
        TalonFxSubsystem s1 = new TalonFxSubsystem("hi", new ITalonFX(Ports.ARM.getTalonFX(), "hi"));
        TalonFxSubsystem s2 = new TalonFxSubsystem("hi2", new ITalonFX(Ports.ARM.getTalonFX(), "hi2"));
        
        var u1 = s1.getControlModeState(ControlMode.POSITION_CURRENT, Degrees.of(0), "u1");
        var u2 = s1.getControlModeState(ControlMode.POSITION_CURRENT, Degrees.of(12), "u2");

        var v1 = s2.getControlModeState(ControlMode.POSITION_CURRENT, Degrees.of(0), "v1");
        var v2 = s2.getControlModeState(ControlMode.POSITION_CURRENT, Degrees.of(67), "v2");

        var g1 = Substates.of(u1, v1).getSuperstate("g1");
        var g2 = Substates.of(u2, v2).getSuperstate("g2");

        sm = new SmBuilder("Superstructure")
            .registerSubsystem(s1, Set.of(u1, u2))
            .registerSubsystem(s2, Set.of(v1, v2))
            .registerSuperstate(g1)
            .registerSuperstate(g2)
            .registerTransition(g1, new Trigger(() -> false), g2)
            .registerTransition(g2, new Trigger(() -> false), g1)
            .setDefault(g1);
    }

}
