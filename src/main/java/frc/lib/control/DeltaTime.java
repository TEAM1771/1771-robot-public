package frc.lib.control;

import org.wpilib.system.Timer;

/**
 * Measures the time between successive calls, for code that runs at an irregular rate.
 *
 * <p>The first call after construction or {@link #reset()} returns a fallback period instead.
 */
public class DeltaTime {
    private static double defaultPeriod_s = 0.02;

    private final boolean deterministic;

    private boolean hasLastTime = false;
    private double lastTime_s;

    /**
     * Creates a new DeltaTime instance.
     *
     * @param deterministic true to use {@link Timer#getTimestamp()}, which replays the same way
     *     every time; false to use the real clock, {@link Timer#getMonotonicTimestamp()}
     */
    public DeltaTime(final boolean deterministic) {
        this.deterministic = deterministic;
        this.lastTime_s = now_s();
    }

    /**
     * Creates a new DeltaTime instance with deterministic timestamps enabled.
     *
     * @see DeltaTime#DeltaTime(boolean)
     */
    public DeltaTime() {
        this(true);
    }

    /**
     * Sets the fallback period returned by {@link #get_s()} when there is no previous call to
     * measure from.
     *
     * @param defaultPeriod_s usually the robot loop period
     */
    public static void setDefaultPeriod(final double defaultPeriod_s) {
        if (!Double.isFinite(defaultPeriod_s) || defaultPeriod_s <= 0) {
            throw new IllegalArgumentException("Default period must be a finite positive value");
        }
        DeltaTime.defaultPeriod_s = defaultPeriod_s;
    }

    /**
     * Gets the delta time (dt) since the last time this method was called.
     *
     * @param orElse_s returns this dt if there is no previous time available to calculate delta
     * @return the measured delta time, in seconds
     */
    public double getOrElse_s(final double orElse_s) {
        final double now_s = now_s();

        final double dt_s = hasLastTime ? now_s - lastTime_s : orElse_s;

        lastTime_s = now_s;
        hasLastTime = true;

        return dt_s;
    }

    /**
     * Gets the delta time (dt) since the last time this method was called, defaulting to the
     * configured default period for the first call.
     *
     * @return the measured delta time, in seconds
     * @see DeltaTime#getOrElse_s(double)
     */
    public double get_s() {
        return getOrElse_s(defaultPeriod_s);
    }

    /**
     * Resets the {@link DeltaTime} such that the next call to {@link DeltaTime#get_s()} will return
     * the default time instead of the delta to the previous call.
     */
    public void reset() {
        hasLastTime = false;
    }

    private double now_s() {
        return deterministic ? Timer.getTimestamp() : Timer.getMonotonicTimestamp();
    }
}
