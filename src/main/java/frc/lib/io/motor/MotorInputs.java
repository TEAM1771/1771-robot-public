package frc.lib.io.motor;

/**
 * The standard set of inputs we log for every motor, read by {@link MotorSignals#read()}.
 *
 * <p>Put one field per motor in an IO's {@code @AutoLog} inputs class:
 *
 * <pre>{@code
 * @AutoLog
 * class ElevatorIOInputs {
 *     public MotorInputs leftMotor = MotorInputs.EMPTY;
 *     public MotorInputs rightMotor = MotorInputs.EMPTY;
 * }
 * }</pre>
 *
 * <p>AdvantageKit logs records as structs (the schema is generated from the record components), so
 * each motor shows up as its own struct, e.g. {@code Elevator/LeftMotor/position_tr}. Initialize
 * fields to {@link #EMPTY}, not {@code null}, so replay has a value before the first log entry.
 *
 * <p>Components must be struct-able: primitives, enums, or other such records.
 *
 * @param connected whether every fast signal was received without error on the last refresh
 * @param position_tr mechanism position
 * @param velocity_tps mechanism velocity
 * @param dutyCycle applied duty cycle, [-1, 1]
 * @param motorVoltage_V applied motor voltage
 * @param torqueCurrent_A torque-producing current
 * @param supplyCurrent_A current drawn from the supply
 * @param motorTemp_C temperature of the motor (on a TalonFXS: its external sensor, 0 if none is
 *     wired)
 * @param controllerTemp_C temperature of the Talon itself (same as {@code motorTemp_C} on a
 *     TalonFX)
 */
public record MotorInputs(
        boolean connected,
        double position_tr,
        double velocity_tps,
        double dutyCycle,
        double motorVoltage_V,
        double torqueCurrent_A,
        double supplyCurrent_A,
        double motorTemp_C) {
    /**
     * All zeros and disconnected: the initial value for inputs fields, so replay never sees {@code
     * null}.
     */
    public static final MotorInputs EMPTY = new MotorInputs(false, 0, 0, 0, 0, 0, 0, 0);
}
