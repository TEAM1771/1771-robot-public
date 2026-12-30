package frc.lib.sim.motors;

import frc.lib.sim.feedback.SimFeedbackSensor;

/**
 * Connects a Phoenix motor controller's sim state to a physics model.
 *
 * <p>Each update feeds the controller's output voltage into the model, then writes the model's
 * mechanism position and velocity back into the controller (and an attached sensor).
 */
public interface SimMotorController {
    /**
     * Attaches a {@link SimFeedbackSensor} that should follow the mechanism. Only one may be
     * attached.
     *
     * @param feedbackSensor the {@link SimFeedbackSensor}
     */
    void attachFeedbackSensor(final SimFeedbackSensor feedbackSensor);

    /**
     * Steps the physics model by {@code dt_s} and copies its state into the controllers.
     *
     * @param dt_s the amount of time since the last update call (in seconds)
     */
    void update(final double dt_s);

    /**
     * Writes a mechanism state directly into the controllers, bypassing the physics model.
     *
     * @param mechanismPosition_tr the position of the simulated mechanism, in rotations
     * @param mechanismVelocity_tps the velocity of the simulated mechanism, in rotations/sec
     */
    void rawUpdate(final double mechanismPosition_tr, final double mechanismVelocity_tps);

    /**
     * Position of the simulated mechanism (after gearing).
     *
     * @return the position, in rotations
     */
    double getAngularPosition_tr();

    /**
     * Velocity of the simulated mechanism (after gearing).
     *
     * @return the velocity, in rotations/sec
     */
    double getAngularVelocity_tps();

    /**
     * Output voltage the controller is applying to the motor(s).
     *
     * @return the output voltage, in volts
     */
    double getMotorVoltage_V();

    /**
     * Torque current through the motor(s).
     *
     * @return the torque current, in amps
     */
    double getMotorCurrent_A();
}
