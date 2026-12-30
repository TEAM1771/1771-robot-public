package frc.lib.sim;

import frc.lib.closeable.ToClose;
import frc.lib.control.DeltaTime;
import java.util.function.DoubleConsumer;
import org.wpilib.system.Notifier;

/**
 * Runs a sim update on its own {@link Notifier}, faster than the robot loop, so closed-loop control
 * in simulation behaves closer to the real device. Used by {@link
 * frc.lib.sim.motors.TalonFXSim#start} and {@link frc.lib.sim.motors.TalonFXSSim#start}.
 */
public final class SimLoop {
    private SimLoop() {}

    /**
     * Starts a periodic sim update. The notifier is owned by {@link ToClose}, which closes it on
     * shutdown.
     *
     * @param label identifies this loop; the notifier is named {@code SimLoop(<label>)}
     * @param period_s how often to run {@code update}, in seconds
     * @param update called every period with the real (non-deterministic) dt since the last call,
     *     in seconds
     */
    public static void start(
            final String label, final double period_s, final DoubleConsumer update) {
        final DeltaTime deltaTime = new DeltaTime(false);
        // The first update has no previous call to measure from, so it steps by
        // this loop's own period
        final Notifier notifier =
                new Notifier(() -> update.accept(deltaTime.getOrElse_s(period_s)));
        ToClose.add(notifier);
        notifier.setName("SimLoop(" + label + ")");
        notifier.startPeriodic(period_s);
    }
}
