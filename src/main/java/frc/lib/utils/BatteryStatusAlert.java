package frc.lib.utils;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.configs.AudioConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.traits.SupportsMusic;
import frc.lib.mode.RobotMode;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.system.RobotController;

/**
 * Plays a warning song on registered motors when the battery is low while the robot is disabled.
 *
 * <p>Call {@link #registerDevice} for each instrument, then {@link #initialize} once, then {@link
 * #periodic()} every loop.
 */
public final class BatteryStatusAlert {
    private static final String LOG_KEY = "BatteryStatusAlert";

    private static final double BATTERY_LOW_THRESHOLD__V = 11.5;
    private static final double BATTERY_LOW_DEBOUNCE__s = 3.0;
    private static final int BATTERY_VOLTAGE_SAMPLES = 20;

    private record WarningSong(String path, int... trackPattern) {}

    private static RobotMode configuredRobotMode;
    private static WarningSong warningSong;
    private static boolean playLowBatterySong;
    private static boolean devicesInitialized = false;
    private static final Orchestra warningOrchestra = new Orchestra();
    private static final List<SupportsMusic> registeredInstruments = new ArrayList<>();
    private static final LinearFilter batteryVoltageFilter =
            LinearFilter.movingAverage(BATTERY_VOLTAGE_SAMPLES);
    private static final Debouncer batteryLowDebouncer =
            new Debouncer(BATTERY_LOW_DEBOUNCE__s, DebounceType.RISING);

    private BatteryStatusAlert() {}

    /** Adds motors to play the warning on. Must be called before {@link #initialize}. */
    public static void registerDevice(final SupportsMusic... devices) {
        if (devicesInitialized) {
            DriverStationErrors.reportWarning(
                    "Attempted to register device after initialization", true);
            return;
        }

        registeredInstruments.addAll(Arrays.asList(devices));
    }

    /**
     * Picks the song file for the robot mode and sets whether registered motors may play while
     * disabled. Skips the motor configuration if the robot is enabled; a later call while disabled
     * does it.
     *
     * @param robotMode the mode the robot code runs in
     * @param playLowBatterySong whether to play the song; the battery status is logged either way
     * @throws IllegalStateException if already initialized with a different robot mode
     */
    public static void initialize(final RobotMode robotMode, final boolean playLowBatterySong) {
        final RobotMode requestedRobotMode =
                Objects.requireNonNull(robotMode, "robotMode must not be null");
        if (configuredRobotMode != null && configuredRobotMode != requestedRobotMode) {
            throw new IllegalStateException(
                    "BatteryStatusAlert was initialized with a different robot mode");
        }

        if (configuredRobotMode == null) {
            configuredRobotMode = requestedRobotMode;
            BatteryStatusAlert.playLowBatterySong = playLowBatterySong;
            warningSong =
                    new WarningSong(
                            switch (requestedRobotMode) {
                                case REAL, REPLAY, DISABLED -> "imperial_simple.chrp";
                                case SIM -> "src/main/deploy/imperial_simple.chrp";
                            },
                            0);
            resetBatteryVoltageFilter();
        }

        if (devicesInitialized || RobotState.isEnabled()) {
            return;
        }

        devicesInitialized = true;

        for (final SupportsMusic instrument : registeredInstruments) {
            configureInstrument(instrument);
        }

        // The debounce timer has been running since this class loaded, so restart it; otherwise a
        // low first reading after a slow startup would play the song right away
        batteryLowDebouncer.calculate(false);
    }

    /**
     * Plays the warning once the filtered battery voltage has stayed below the threshold for a few
     * seconds while disabled, and stops it when that's no longer true. Only logs the battery status
     * if the song is turned off.
     *
     * @throws IllegalStateException if {@link #initialize} hasn't been called
     */
    public static void periodic() {
        if (configuredRobotMode == null) {
            throw new IllegalStateException(
                    "BatteryStatusAlert.initialize must be called before periodic");
        }

        final double batteryVoltage_V =
                batteryVoltageFilter.calculate(RobotController.getBatteryVoltage());
        final boolean batteryLowWhileDisabled =
                batteryLowDebouncer.calculate(
                        batteryVoltage_V < BATTERY_LOW_THRESHOLD__V && RobotState.isDisabled());

        Logger.recordOutput(LOG_KEY + "/BatteryVoltage_V", batteryVoltage_V);
        Logger.recordOutput(LOG_KEY + "/BatteryLowThreshold_V", BATTERY_LOW_THRESHOLD__V);
        Logger.recordOutput(LOG_KEY + "/BatteryLowWhileDisabled", batteryLowWhileDisabled);

        if (!playLowBatterySong) {
            return;
        }

        if (batteryLowWhileDisabled && !warningOrchestra.isPlaying()) {
            playBatteryWarning();
        } else if (!batteryLowWhileDisabled && warningOrchestra.isPlaying()) {
            stopBatteryWarning();
        }
    }

    /**
     * Fills the voltage filter with the current battery voltage, for example after swapping
     * batteries.
     */
    public static void resetBatteryVoltageFilter() {
        final double[] voltages_V = new double[BATTERY_VOLTAGE_SAMPLES];
        Arrays.fill(voltages_V, RobotController.getBatteryVoltage());
        batteryVoltageFilter.reset(voltages_V, new double[0]);
    }

    private static void configureInstrument(final SupportsMusic instrument) {
        if (!(instrument instanceof TalonFX talonFX)) {
            return;
        }

        // Applying audio configs replaces all of them, so read the motor's beep settings first
        final AudioConfigs audioConfigs = new AudioConfigs();
        if (!Phoenix6Utils.tryUntilOk(
                        talonFX, () -> talonFX.getConfigurator().refresh(audioConfigs))
                .isOK()) {
            return;
        }

        audioConfigs.withAllowMusicDurDisable(playLowBatterySong);
        Phoenix6Utils.tryUntilOk(talonFX, () -> talonFX.getConfigurator().apply(audioConfigs));
    }

    private static void playBatteryWarning() {
        if (registeredInstruments.isEmpty()) {
            return;
        }

        final SupportsMusic firstInstrument = registeredInstruments.getFirst();
        Phoenix6Utils.tryUntilOk(firstInstrument, warningOrchestra::clearInstruments);

        final int[] pattern = warningSong.trackPattern();
        for (int i = 0; i < registeredInstruments.size(); i++) {
            final SupportsMusic instrument = registeredInstruments.get(i);
            final int track = pattern.length == 0 ? 0 : pattern[i % pattern.length];

            if (track >= 0) {
                Phoenix6Utils.tryUntilOk(
                        instrument, () -> warningOrchestra.addInstrument(instrument, track));
            }
        }

        Phoenix6Utils.tryUntilOk(
                firstInstrument, () -> warningOrchestra.loadMusic(warningSong.path()));
        Phoenix6Utils.tryUntilOk(firstInstrument, warningOrchestra::play);
    }

    private static void stopBatteryWarning() {
        if (registeredInstruments.isEmpty()) {
            return;
        }

        final SupportsMusic firstInstrument = registeredInstruments.getFirst();
        Phoenix6Utils.tryUntilOk(firstInstrument, warningOrchestra::stop);
    }
}
