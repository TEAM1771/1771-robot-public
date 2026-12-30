package frc.lib.loop;

/**
 * Something that reads its inputs and then acts on them once per robot loop. Extend {@link
 * IOMechanism} for hardware that commands require, or {@link IOService} for background code that
 * runs every loop.
 */
public interface IOPeriodic {
    /**
     * Reads and logs inputs. An {@link IOMechanism}'s runs before the command scheduler; an {@link
     * IOService}'s runs after it, just before its {@link #processOutputs()}.
     */
    void updateInputs();

    /** Computes and logs outputs from the latest inputs. Runs after the command scheduler. */
    void processOutputs();
}
