package frc.lib.io.cancoder;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.traits.CommonDevice;
import frc.lib.io.DeviceSignals;
import frc.lib.io.SignalRates;
import frc.lib.utils.StatusSignals;
import java.util.Objects;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/**
 * The {@link CANcoderInputs} status signals of a {@link CANcoder}.
 *
 * <p>Use {@link #unmanaged} for a CANcoder whose signal rates something else already manages, like
 * a CTRE swerve drivetrain's. The fast group below only sets rates for managed signals; unmanaged
 * ones keep whatever rates they already had.
 *
 * @see DeviceSignals
 */
public final class CANcoderSignals implements DeviceSignals<CANcoderInputs> {
    private final CANcoder canCoder;

    // Public so an IO can retune them with setUpdateFrequency(...)

    /** Fast: continuous (unwrapped) position. */
    public final StatusSignal<Angle> position;

    /** Fast: absolute position, wrapped per the magnet sensor config. */
    public final StatusSignal<Angle> absolutePosition;

    /** Fast: velocity. */
    public final StatusSignal<AngularVelocity> velocity;

    private final BaseStatusSignal[] signals;

    /**
     * Sets up the signals at {@link SignalRates#DEFAULT}.
     *
     * @param canCoder the CANcoder
     */
    public CANcoderSignals(final CANcoder canCoder) {
        this(canCoder, SignalRates.DEFAULT);
    }

    /**
     * Sets up the signals at one-off rates. Only {@link SignalRates#fast_Hz()} is used.
     *
     * @param canCoder the CANcoder
     * @param rates rates for this CANcoder, in place of the default
     */
    public CANcoderSignals(final CANcoder canCoder, final SignalRates rates) {
        this(canCoder, Objects.requireNonNull(rates, "rates must not be null"), true);
    }

    /**
     * Sets up the signals without changing any update frequency or optimizing the CANcoder's bus
     * utilization: they're only registered with {@link StatusSignals} and read. For CANcoders used
     * by code that sets its own rates, like a CTRE swerve drivetrain fusing them into its steer
     * motors, which {@link SignalRates} and bus optimization would override.
     *
     * @param canCoder the CANcoder
     * @return signals for {@code canCoder} at their current rates
     */
    public static CANcoderSignals unmanaged(final CANcoder canCoder) {
        return new CANcoderSignals(canCoder, null, false);
    }

    private CANcoderSignals(
            final CANcoder canCoder, final SignalRates rates, final boolean manageRates) {
        this.canCoder = canCoder;

        position = canCoder.getPosition(false);
        absolutePosition = canCoder.getAbsolutePosition(false);
        velocity = canCoder.getVelocity(false);

        signals = new BaseStatusSignal[] {position, absolutePosition, velocity};

        if (manageRates) {
            DeviceSignals.setup(canCoder, rates, signals, new BaseStatusSignal[] {});
        } else {
            StatusSignals.register(canCoder.getNetwork(), signals);
        }
    }

    @Override
    public CommonDevice getDevice() {
        return canCoder;
    }

    @Override
    public CANcoderInputs read() {
        return new CANcoderInputs(
                BaseStatusSignal.isAllGood(signals),
                position.getValueAsDouble(),
                absolutePosition.getValueAsDouble(),
                velocity.getValueAsDouble());
    }
}
