package frc.lib.loop;

import java.util.LinkedHashSet;
import java.util.Set;

/**
 * Background code that runs every robot loop and that other code depends on, but that commands
 * don't require: controllers, groups that coordinate several mechanisms, vision, or state trackers.
 *
 * <p>Every instance registers itself on construction; the robot loop must call {@link #runAll()}
 * once per loop, after the command scheduler. For hardware that commands require, use {@link
 * IOMechanism}.
 */
public abstract class IOService implements IOPeriodic {
    private static final Set<IOService> services = new LinkedHashSet<>();

    // Registering half-built is fine: the loop only runs once every service is constructed
    @SuppressWarnings("this-escape")
    public IOService() {
        register(this);
    }

    /** Calls {@link #updateInputs()} and then {@link #processOutputs()} on every service. */
    public static void runAll() {
        for (final IOService service : services) {
            service.updateInputs();
        }

        for (final IOService service : services) {
            service.processOutputs();
        }
    }

    private static void register(final IOService service) {
        services.add(service);
    }
}
