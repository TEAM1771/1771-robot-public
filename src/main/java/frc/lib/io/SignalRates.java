package frc.lib.io;

/**
 * Update frequencies for a device's standard status signals: {@code fast_Hz} for the signals
 * control and logging read every loop, {@code slow_Hz} for slow-changing diagnostics like
 * temperatures.
 *
 * <p>Signals classes built without explicit rates use {@link #DEFAULT}. Pass a {@code SignalRates}
 * to a signals constructor for one-off rates.
 *
 * @param fast_Hz update frequency of the fast signals
 * @param slow_Hz update frequency of the slow signals
 */
public record SignalRates(double fast_Hz, double slow_Hz) {
    /** The rates signals classes use when none are given. */
    public static final SignalRates DEFAULT = new SignalRates(100, 4);
}
