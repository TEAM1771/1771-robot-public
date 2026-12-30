package frc.lib.io.canrange;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.traits.CommonDevice;
import frc.lib.io.DeviceSignals;
import frc.lib.io.SignalRates;
import java.util.Objects;
import org.wpilib.units.measure.Distance;

/**
 * The {@link CANrangeInputs} status signals of a {@link CANrange}.
 *
 * @see DeviceSignals
 */
public final class CANrangeSignals implements DeviceSignals<CANrangeInputs> {
    private final CANrange canRange;

    // Public so an IO can retune them with setUpdateFrequency(...)

    /** Fast: whether a target is detected. */
    public final StatusSignal<Boolean> isDetected;

    /** Fast: distance to the target. */
    public final StatusSignal<Distance> distance;

    /** Fast: standard deviation of the distance measurement. */
    public final StatusSignal<Distance> distanceStdDev;

    /** Fast: strength of the returned signal. */
    public final StatusSignal<Double> signalStrength;

    /** Slow: ambient infrared light. */
    public final StatusSignal<Double> ambientSignal;

    private final BaseStatusSignal[] fastSignals;

    /**
     * Sets up the signals at {@link SignalRates#DEFAULT}.
     *
     * @param canRange the CANrange
     */
    public CANrangeSignals(final CANrange canRange) {
        this(canRange, SignalRates.DEFAULT);
    }

    /**
     * Sets up the signals at one-off rates.
     *
     * @param canRange the CANrange
     * @param rates rates for this CANrange, in place of the default
     */
    public CANrangeSignals(final CANrange canRange, final SignalRates rates) {
        Objects.requireNonNull(rates, "rates must not be null");
        this.canRange = canRange;

        isDetected = canRange.getIsDetected(false);
        distance = canRange.getDistance(false);
        distanceStdDev = canRange.getDistanceStdDev(false);
        signalStrength = canRange.getSignalStrength(false);
        ambientSignal = canRange.getAmbientSignal(false);

        fastSignals = new BaseStatusSignal[] {isDetected, distance, distanceStdDev, signalStrength};

        DeviceSignals.setup(canRange, rates, fastSignals, new BaseStatusSignal[] {ambientSignal});
    }

    @Override
    public CommonDevice getDevice() {
        return canRange;
    }

    @Override
    public CANrangeInputs read() {
        return new CANrangeInputs(
                BaseStatusSignal.isAllGood(fastSignals),
                isDetected.getValue(),
                distance.getValueAsDouble(),
                distanceStdDev.getValueAsDouble(),
                signalStrength.getValueAsDouble(),
                ambientSignal.getValueAsDouble());
    }
}
