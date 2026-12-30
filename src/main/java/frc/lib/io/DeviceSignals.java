package frc.lib.io;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.traits.CommonDevice;
import frc.lib.utils.Phoenix6Utils;
import frc.lib.utils.StatusSignals;

/**
 * Holds the standard status signals of one Phoenix 6 device and reads them into an inputs record
 * {@code I} (e.g. {@link frc.lib.io.motor.MotorSignals} into {@link frc.lib.io.motor.MotorInputs};
 * see also {@link frc.lib.io.cancoder.CANcoderSignals}, {@link
 * frc.lib.io.canrange.CANrangeSignals}).
 *
 * <p>Implementations grab their signals in the constructor, then call {@link #setup} once to
 *
 * <ol>
 *   <li>register them with {@link StatusSignals} so {@link StatusSignals#refreshAll()} refreshes
 *       them,
 *   <li>set their update frequencies from a {@link SignalRates},
 *   <li>call {@link CommonDevice#optimizeBusUtilization()} on the device.
 * </ol>
 *
 * <p>Bus optimization slows every signal of the device that was never given an explicit update
 * frequency down to 4 Hz, unless it shares a status frame with one that was. An explicit {@code
 * setUpdateFrequency} still takes effect afterward, so both of these work after construction:
 *
 * <pre>{@code
 * signals = new MotorSignals(motor);
 *
 * // change the rate of standard signals
 * signals.setUpdateFrequency(250, signals.position, signals.velocity);
 *
 * // add an extra signal: registered for refresh + given a rate; log its value in the IO's own inputs
 * closedLoopReference = signals.add(100, motor.getClosedLoopReference(false));
 * }</pre>
 *
 * <p>Any other signal is slowed to 4 Hz as above, and isn't refreshed by {@link
 * StatusSignals#refreshAll()}.
 *
 * @param <I> the inputs record {@link #read()} returns; logged by AdvantageKit as a struct
 */
public interface DeviceSignals<I extends Record> {
    /**
     * The device these signals come from.
     *
     * @return the device
     */
    CommonDevice getDevice();

    /**
     * Builds an inputs record from the standard signals. Does not refresh them; {@link
     * StatusSignals#refreshAll()} does that once per loop, before inputs are updated.
     *
     * @return the latest values of the standard signals
     */
    I read();

    /**
     * Sets the update frequency of some of this device's signals (standard or {@link #add added}).
     *
     * @param frequency_Hz the update frequency; 0 disables the signals
     * @param signals signals of this device
     */
    default void setUpdateFrequency(final double frequency_Hz, final BaseStatusSignal... signals) {
        Phoenix6Utils.tryUntilOk(
                getDevice(),
                () -> BaseStatusSignal.setUpdateFrequencyForAll(frequency_Hz, signals));
    }

    /**
     * Sets up an extra signal from this device: registers it with {@link StatusSignals} (so it's
     * refreshed with everything else) and sets its update frequency.
     *
     * @param frequency_Hz the update frequency
     * @param signal a signal of this device, e.g. {@code motor.getClosedLoopReference(false)}
     * @param <T> the signal's value type
     * @return {@code signal}, for assigning to a field
     */
    default <T> StatusSignal<T> add(final double frequency_Hz, final StatusSignal<T> signal) {
        StatusSignals.register(getDevice().getNetwork(), signal);
        setUpdateFrequency(frequency_Hz, signal);
        return signal;
    }

    /**
     * Registers, rates, and bus-optimizes a device's standard signals. Call once at the end of the
     * constructor.
     *
     * @param device the device the signals come from
     * @param rates rates for the two groups
     * @param fastSignals signals updated at {@link SignalRates#fast_Hz()}
     * @param slowSignals signals updated at {@link SignalRates#slow_Hz()}
     */
    static void setup(
            final CommonDevice device,
            final SignalRates rates,
            final BaseStatusSignal[] fastSignals,
            final BaseStatusSignal[] slowSignals) {
        StatusSignals.register(device.getNetwork(), fastSignals);
        StatusSignals.register(device.getNetwork(), slowSignals);

        if (fastSignals.length > 0) {
            Phoenix6Utils.tryUntilOk(
                    device,
                    () -> BaseStatusSignal.setUpdateFrequencyForAll(rates.fast_Hz(), fastSignals));
        }
        if (slowSignals.length > 0) {
            Phoenix6Utils.tryUntilOk(
                    device,
                    () -> BaseStatusSignal.setUpdateFrequencyForAll(rates.slow_Hz(), slowSignals));
        }

        Phoenix6Utils.tryUntilOk(device, device::optimizeBusUtilization);
    }
}
