package org.redtierobotics.lib.subsystem.statemachine;

import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;

public class SmDecision extends SmTrigger {
    final AtomicBoolean override;

    private SmDecision(AtomicBoolean override, String key) {
        super(override::get, key);
        this.override = override;
    }

    public static SmDecision named(String key) {
        return new SmDecision(new AtomicBoolean(false), key);
    }
    
    @Override
    public Set<SmDecision> getDecisions() {
        return Set.of(this);
    }

    public void override(boolean override) {
        this.override.set(override);
    }
}
