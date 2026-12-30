package frc.lib.sim;

/** Shared simulation helpers. */
public final class SimUtils {
    private SimUtils() {}

    /**
     * Models static friction: voltages smaller than {@code frictionVoltage_V} produce no motion,
     * and larger ones lose {@code frictionVoltage_V} of magnitude.
     *
     * @param motorVoltage_V voltage output by the motor
     * @param frictionVoltage_V voltage required to overcome friction
     * @return friction-dampened motor voltage
     */
    public static double addMotorFriction(
            final double motorVoltage_V, final double frictionVoltage_V) {
        return Math.abs(motorVoltage_V) < frictionVoltage_V
                ? 0
                : motorVoltage_V - Math.copySign(frictionVoltage_V, motorVoltage_V);
    }
}
