package frc.lib.utils;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.hardware.traits.CommonDevice;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;

/** Helpers for configuring CTRE Phoenix 6 devices and reporting their status codes. */
public final class Phoenix6Utils {
    private Phoenix6Utils() {}

    /**
     * Enables both soft limits on a {@link TalonFX} at the given thresholds, keeping its other
     * limit settings.
     *
     * @param talonFX the {@link TalonFX} to configure
     * @param reverseSoftLimit_tr the reverse soft limit, in rotations
     * @param forwardSoftLimit_tr the forward soft limit, in rotations
     * @return the {@link StatusCode} after applying
     */
    @SuppressWarnings("UnusedReturnValue")
    public static StatusCode configureTalonFXSoftLimits(
            final TalonFX talonFX,
            final double reverseSoftLimit_tr,
            final double forwardSoftLimit_tr) {
        return tryUntilOk(
                talonFX,
                () ->
                        talonFX.getConfigurator()
                                .apply(softLimitConfigs(reverseSoftLimit_tr, forwardSoftLimit_tr)));
    }

    /**
     * Enables both soft limits on a {@link TalonFXS} at the given thresholds, keeping its other
     * limit settings.
     *
     * @param talonFXS the {@link TalonFXS} to configure
     * @param reverseSoftLimit_tr the reverse soft limit, in rotations
     * @param forwardSoftLimit_tr the forward soft limit, in rotations
     * @return the {@link StatusCode} after applying
     */
    @SuppressWarnings("UnusedReturnValue")
    public static StatusCode configureTalonFXSSoftLimits(
            final TalonFXS talonFXS,
            final double reverseSoftLimit_tr,
            final double forwardSoftLimit_tr) {
        return tryUntilOk(
                talonFXS,
                () ->
                        talonFXS.getConfigurator()
                                .apply(softLimitConfigs(reverseSoftLimit_tr, forwardSoftLimit_tr)));
    }

    private static SoftwareLimitSwitchConfigs softLimitConfigs(
            final double reverseSoftLimit_tr, final double forwardSoftLimit_tr) {
        return new SoftwareLimitSwitchConfigs()
                .withReverseSoftLimitThreshold(reverseSoftLimit_tr)
                .withReverseSoftLimitEnable(true)
                .withForwardSoftLimitThreshold(forwardSoftLimit_tr)
                .withForwardSoftLimitEnable(true);
    }

    /**
     * Calls {@code apply} until it returns an OK {@link StatusCode}, up to {@code maxAttempts}
     * times. Each retry is reported to the Driver Station as a warning, and a final failure as an
     * error.
     *
     * @param device the {@link CommonDevice} associated with the callback
     * @param maxAttempts the maximum number of attempts
     * @param apply the callback
     * @return the last {@link StatusCode}
     */
    public static StatusCode tryUntilOk(
            final CommonDevice device, final int maxAttempts, final Supplier<StatusCode> apply) {
        StatusCode status = StatusCode.OK;
        for (int i = 0; i < maxAttempts; i++) {
            status = apply.get();
            if (status.isOK()) {
                return status;
            } else if (i < maxAttempts - 1) {
                DriverStationErrors.reportWarning(
                        String.format(
                                "Attempt %d failed on device %d: %s, retrying",
                                i + 1, device.getDeviceID(), status.getName()),
                        true);
            }
        }

        reportIfNotOk(device, status);
        return status;
    }

    /**
     * {@link #tryUntilOk(CommonDevice, int, Supplier)} with up to 2 attempts.
     *
     * @param device the {@link CommonDevice} associated with the callback
     * @param apply the callback
     * @return the last {@link StatusCode}
     */
    public static StatusCode tryUntilOk(
            final CommonDevice device, final Supplier<StatusCode> apply) {
        return tryUntilOk(device, 2, apply);
    }

    /**
     * Reports {@code statusCode} to the Driver Station as an error if it isn't OK.
     *
     * @param device the {@link CommonDevice} that generated the {@link StatusCode}
     * @param statusCode the {@link StatusCode}
     */
    public static void reportIfNotOk(final CommonDevice device, final StatusCode statusCode) {
        if (!statusCode.isOK()) {
            DriverStationErrors.reportError(
                    String.format(
                            "Failed on device %d: %s", device.getDeviceID(), statusCode.getName()),
                    true);
        }
    }
}
