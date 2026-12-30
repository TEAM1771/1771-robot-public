package frc.lib.sim.feedback;

/**
 * Phoenix sensor whose sim state follows a simulated mechanism. Positions and velocities are the
 * mechanism's; each implementation converts them to its own sensor reading.
 */
public interface SimFeedbackSensor {
    /**
     * Sets the simulated supply voltage of the {@link SimFeedbackSensor}.
     *
     * @param supplyVoltage_V the supply voltage, in volts
     */
    void setSupplyVoltage(final double supplyVoltage_V);

    /**
     * Sets the simulated raw position of the {@link SimFeedbackSensor}.
     *
     * @param position_tr the mechanism position, in rotations
     */
    void setRawPosition(final double position_tr);

    /**
     * Adds to the simulated position of the {@link SimFeedbackSensor}.
     *
     * @param delta_tr the change in mechanism position, in rotations
     */
    default void addPosition(final double delta_tr) {}

    /**
     * Sets the simulated velocity of the {@link SimFeedbackSensor}.
     *
     * @param velocity_tps the mechanism velocity, in rotations per second
     */
    default void setVelocity(final double velocity_tps) {}
}
