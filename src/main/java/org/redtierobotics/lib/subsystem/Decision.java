package org.redtierobotics.lib.subsystem;

import java.util.concurrent.atomic.AtomicBoolean;

public class Decision extends Trigger {
    final AtomicBoolean override;

    private Decision(AtomicBoolean ovr, String key) {
        super(ovr::get, key);
        this.override = ovr;
    }

    public static Decision named(String key) {
        return new Decision(new AtomicBoolean(false), key);
    }
    
    public void override(boolean override) {
        this.override.set(override);
    }
}
