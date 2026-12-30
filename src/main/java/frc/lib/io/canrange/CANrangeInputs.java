package frc.lib.io.canrange;

/**
 * The standard set of inputs we log for a {@link com.ctre.phoenix6.hardware.CANrange}, read by
 * {@link CANrangeSignals#read()}. Used like {@link frc.lib.io.motor.MotorInputs}.
 *
 * @param connected whether every fast signal was received without error on the last refresh
 * @param targetDetected whether the CANrange sees a target (per its proximity config)
 * @param distance_m distance to the target
 * @param distanceStdDev_m standard deviation of the distance measurement
 * @param signalStrength strength of the returned signal; low values mean a less trustworthy
 *     measurement
 * @param ambientSignal ambient infrared light (diagnostic)
 */
public record CANrangeInputs(
        boolean connected,
        boolean targetDetected,
        double distance_m,
        double distanceStdDev_m,
        double signalStrength,
        double ambientSignal) {
    /**
     * All zeros and disconnected: the initial value for inputs fields, so replay never sees {@code
     * null}.
     */
    public static final CANrangeInputs EMPTY = new CANrangeInputs(false, false, 0, 0, 0, 0);
}
