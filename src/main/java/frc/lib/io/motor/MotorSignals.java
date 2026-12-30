package frc.lib.io.motor;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.traits.CommonDevice;
import com.ctre.phoenix6.hardware.traits.CommonTalon;
import com.ctre.phoenix6.hardware.traits.HasExternalMotor;
import com.ctre.phoenix6.hardware.traits.SupportsMusic;
import frc.lib.io.DeviceSignals;
import frc.lib.io.SignalRates;
import frc.lib.utils.BatteryStatusAlert;
import frc.lib.utils.StatusSignals;
import java.util.Objects;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/**
 * The {@link MotorInputs} status signals of any Talon ({@link com.ctre.phoenix6.hardware.TalonFX}
 * or {@link com.ctre.phoenix6.hardware.TalonFXS}). Also registers the motor with {@link
 * BatteryStatusAlert} if it {@link SupportsMusic}, which a TalonFXS doesn't.
 *
 * <pre>{@code
 * private final MotorSignals signals = new MotorSignals(motor);                        // default rates
 * private final MotorSignals signals = new MotorSignals(motor, new SignalRates(250, 4)); // one-off rates
 *
 * public void updateInputs(final XIOInputs inputs) {
 *     inputs.motor = signals.read();
 * }
 * }</pre>
 *
 * <p>A {@link com.ctre.phoenix6.controls.Follower} needs its leader's DutyCycle, MotorVoltage, or
 * TorqueCurrent signal, matching the leader's control output type, at 20 Hz or faster. All three
 * are fast signals here, so a leader's fast rate must be at least 20 Hz.
 *
 * <p>On a TalonFX, motor and controller are one unit, so {@code motorTemp} and {@code
 * controllerTemp} are the same signal. On a TalonFXS, {@code motorTemp} is the external motor
 * temperature sensor, which reads 0 if none is wired.
 *
 * <p>Use {@link #unmanaged} for a motor whose signal rates something else already manages, like a
 * CTRE swerve drivetrain's. The fast and slow groups below only set rates for managed signals;
 * unmanaged ones keep whatever rates they already had.
 *
 * @see DeviceSignals
 */
public final class MotorSignals implements DeviceSignals<MotorInputs> {
    private final CommonTalon motor;

    // Public so an IO can retune them with setUpdateFrequency(...)

    /** Fast: mechanism position. */
    public final StatusSignal<Angle> position;

    /** Fast: mechanism velocity. */
    public final StatusSignal<AngularVelocity> velocity;

    /** Fast: applied duty cycle. */
    public final StatusSignal<Double> dutyCycle;

    /** Fast: applied motor voltage. */
    public final StatusSignal<Voltage> motorVoltage;

    /** Fast: torque-producing current. */
    public final StatusSignal<Current> torqueCurrent;

    /** Fast: current drawn from the supply. */
    public final StatusSignal<Current> supplyCurrent;

    /** Slow: motor temperature. */
    public final StatusSignal<Temperature> motorTemp;

    private final BaseStatusSignal[] fastSignals;

    /**
     * Sets up the signals at {@link SignalRates#DEFAULT}.
     *
     * @param motor a TalonFX or TalonFXS
     */
    public MotorSignals(final CommonTalon motor) {
        this(motor, SignalRates.DEFAULT);
    }

    /**
     * Sets up the signals at one-off rates.
     *
     * @param motor a TalonFX or TalonFXS
     * @param rates rates for this motor, in place of the default
     */
    public MotorSignals(final CommonTalon motor, final SignalRates rates) {
        this(motor, Objects.requireNonNull(rates, "rates must not be null"), true);
    }

    /**
     * Sets up the signals without changing any update frequency or optimizing the motor's bus
     * utilization: they're only registered with {@link StatusSignals} and read. For motors owned by
     * code that sets its own rates, like a CTRE swerve drivetrain, which {@link SignalRates} and
     * bus optimization would override.
     *
     * @param motor a TalonFX or TalonFXS
     * @return signals for {@code motor} at their current rates
     */
    public static MotorSignals unmanaged(final CommonTalon motor) {
        return new MotorSignals(motor, null, false);
    }

    private MotorSignals(
            final CommonTalon motor, final SignalRates rates, final boolean manageRates) {
        this.motor = motor;

        position = motor.getPosition(false);
        velocity = motor.getVelocity(false);
        dutyCycle = motor.getDutyCycle(false);
        motorVoltage = motor.getMotorVoltage(false);
        torqueCurrent = motor.getTorqueCurrent(false);
        supplyCurrent = motor.getSupplyCurrent(false);
        motorTemp =
                motor instanceof HasExternalMotor external
                        ? external.getExternalMotorTemp(false)
                        : motor.getDeviceTemp(false);

        fastSignals =
                new BaseStatusSignal[] {
                    position, velocity, dutyCycle, motorVoltage, torqueCurrent, supplyCurrent
                };

        final BaseStatusSignal[] slowSignals = new BaseStatusSignal[] {motorTemp};
        if (manageRates) {
            DeviceSignals.setup(motor, rates, fastSignals, slowSignals);
        } else {
            StatusSignals.register(motor.getNetwork(), fastSignals);
            StatusSignals.register(motor.getNetwork(), slowSignals);
        }

        if (motor instanceof SupportsMusic instrument) {
            BatteryStatusAlert.registerDevice(instrument);
        }
    }

    @Override
    public CommonDevice getDevice() {
        return motor;
    }

    @Override
    public MotorInputs read() {
        return new MotorInputs(
                BaseStatusSignal.isAllGood(fastSignals),
                position.getValueAsDouble(),
                velocity.getValueAsDouble(),
                dutyCycle.getValueAsDouble(),
                motorVoltage.getValueAsDouble(),
                torqueCurrent.getValueAsDouble(),
                supplyCurrent.getValueAsDouble(),
                motorTemp.getValueAsDouble());
    }
}
