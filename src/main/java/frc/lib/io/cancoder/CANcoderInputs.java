package frc.lib.io.cancoder;

/**
 * The standard set of inputs we log for a {@link com.ctre.phoenix6.hardware.CANcoder}, read by
 * {@link CANcoderSignals#read()}. Used like {@link frc.lib.io.motor.MotorInputs}.
 *
 * @param connected whether every signal was received without error on the last refresh
 * @param position_tr position (continuous, i.e. not wrapped)
 * @param absolutePosition_tr absolute position, wrapped per {@code
 *     MagnetSensor.AbsoluteSensorDiscontinuityPoint}
 * @param velocity_tps velocity
 */
public record CANcoderInputs(
        boolean connected, double position_tr, double absolutePosition_tr, double velocity_tps) {
    /**
     * All zeros and disconnected: the initial value for inputs fields, so replay never sees {@code
     * null}.
     */
    public static final CANcoderInputs EMPTY = new CANcoderInputs(false, 0, 0, 0);
}
