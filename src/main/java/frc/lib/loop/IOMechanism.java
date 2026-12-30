package frc.lib.loop;

import java.util.LinkedHashSet;
import java.util.Set;
import org.wpilib.command3.Mechanism;

/**
 * A command-scheduler {@link Mechanism} that also takes part in the input/output loop: hardware
 * that commands require, like a drivetrain or an arm.
 *
 * <p>Every instance registers itself on construction; the robot loop must call {@link
 * #runUpdateInputs()} before the scheduler and {@link #runProcessOutputs()} after it. For loop
 * participants that commands don't require, use {@link IOService}.
 */
public abstract class IOMechanism implements Mechanism, IOPeriodic {
    private static final Set<IOMechanism> mechanisms = new LinkedHashSet<>();

    // Registering half-built is fine: the loop only runs once every mechanism is constructed
    @SuppressWarnings("this-escape")
    public IOMechanism() {
        register(this);
    }

    /** Calls {@link #updateInputs()} on every mechanism. */
    public static void runUpdateInputs() {
        for (final IOMechanism mechanism : mechanisms) {
            mechanism.updateInputs();
        }
    }

    /** Calls {@link #processOutputs()} on every mechanism. */
    public static void runProcessOutputs() {
        for (final IOMechanism mechanism : mechanisms) {
            mechanism.processOutputs();
        }
    }

    private static void register(final IOMechanism mechanism) {
        mechanisms.add(mechanism);
    }
}
