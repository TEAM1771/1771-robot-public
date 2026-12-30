package frc.lib.sim;

import java.util.function.DoubleSupplier;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.math.system.NumericalIntegration;
import org.wpilib.simulation.LinearSystemSim;
import org.wpilib.system.RobotController;

/**
 * WPILib-style elevator simulation whose gravity scales with the elevator's tilt.
 *
 * <p>Based on WPILib's {@code ElevatorSim}; the supplied angle (radians from horizontal) sets how
 * much of gravity acts along the carriage's travel.
 */
public class PivotingElevatorSim extends LinearSystemSim<N2, N1, N2> {
    private final DCMotor gearbox;
    private final double minHeight_m;
    private final double maxHeight_m;
    private final boolean simulateGravity;
    private final DoubleSupplier angleFromHorizontalSupplier_rad;

    /**
     * Creates a simulated elevator mechanism.
     *
     * @param plant The linear system that represents the elevator. This system can be created with
     *     {@code Models.linearPositionFromPhysicalConstants(...)}.
     * @param gearbox The type of and number of motors in the elevator gearbox.
     * @param minHeight_m The min allowable height of the elevator.
     * @param maxHeight_m The max allowable height of the elevator.
     * @param simulateGravity Whether gravity should be simulated or not.
     * @param startingHeight_m The starting height of the elevator.
     * @param angleFromHorizontalSupplier_rad The elevator's current tilt from horizontal, read
     *     every update.
     * @param measurementStdDevs The standard deviations of the measurements. Can be omitted if no
     *     noise is desired. If present must have 2 elements: position, then velocity.
     */
    // Calling setState is fine: it runs last, after every field is set
    @SuppressWarnings("this-escape")
    public PivotingElevatorSim(
            final LinearSystem<N2, N1, N2> plant,
            final DCMotor gearbox,
            final double minHeight_m,
            final double maxHeight_m,
            final boolean simulateGravity,
            final double startingHeight_m,
            final DoubleSupplier angleFromHorizontalSupplier_rad,
            final double... measurementStdDevs) {
        super(plant, measurementStdDevs);
        this.gearbox = gearbox;
        this.minHeight_m = minHeight_m;
        this.maxHeight_m = maxHeight_m;
        this.simulateGravity = simulateGravity;
        this.angleFromHorizontalSupplier_rad = angleFromHorizontalSupplier_rad;

        setState(startingHeight_m, 0);
    }

    /**
     * Creates a simulated elevator mechanism.
     *
     * @param kV The velocity gain, in volts/(meter/sec).
     * @param kA The acceleration gain, in volts/(meter/sec^2).
     * @param gearbox The type of and number of motors in the elevator gearbox.
     * @param minHeight_m The min allowable height of the elevator.
     * @param maxHeight_m The max allowable height of the elevator.
     * @param simulateGravity Whether gravity should be simulated or not.
     * @param startingHeight_m The starting height of the elevator.
     * @param angleFromHorizontalSupplier_rad The elevator's current tilt from horizontal, read
     *     every update.
     * @param measurementStdDevs The standard deviations of the measurements. Can be omitted if no
     *     noise is desired. If present must have 2 elements: position, then velocity.
     */
    public PivotingElevatorSim(
            final double kV,
            final double kA,
            final DCMotor gearbox,
            final double minHeight_m,
            final double maxHeight_m,
            final boolean simulateGravity,
            final double startingHeight_m,
            final DoubleSupplier angleFromHorizontalSupplier_rad,
            final double... measurementStdDevs) {
        this(
                Models.linearPositionFromSysId(kV, kA),
                gearbox,
                minHeight_m,
                maxHeight_m,
                simulateGravity,
                startingHeight_m,
                angleFromHorizontalSupplier_rad,
                measurementStdDevs);
    }

    /**
     * Creates a simulated elevator mechanism.
     *
     * @param gearbox The type of and number of motors in the elevator gearbox.
     * @param gearing The reduction between the motors and the drum (numbers greater than 1
     *     represent reductions).
     * @param carriageMass_kg The mass of the elevator carriage.
     * @param drumRadius_m The radius of the drum that the elevator spool is wrapped around.
     * @param minHeight_m The min allowable height of the elevator.
     * @param maxHeight_m The max allowable height of the elevator.
     * @param simulateGravity Whether gravity should be simulated or not.
     * @param startingHeight_m The starting height of the elevator.
     * @param angleFromHorizontalSupplier_rad The elevator's current tilt from horizontal, read
     *     every update.
     * @param measurementStdDevs The standard deviations of the measurements. Can be omitted if no
     *     noise is desired. If present must have 2 elements: position, then velocity.
     */
    public PivotingElevatorSim(
            final DCMotor gearbox,
            final double gearing,
            final double carriageMass_kg,
            final double drumRadius_m,
            final double minHeight_m,
            final double maxHeight_m,
            final boolean simulateGravity,
            final double startingHeight_m,
            final DoubleSupplier angleFromHorizontalSupplier_rad,
            final double... measurementStdDevs) {
        this(
                Models.linearPositionFromPhysicalConstants(
                        gearbox, carriageMass_kg, drumRadius_m, gearing),
                gearbox,
                minHeight_m,
                maxHeight_m,
                simulateGravity,
                startingHeight_m,
                angleFromHorizontalSupplier_rad,
                measurementStdDevs);
    }

    /**
     * Sets the elevator's state. The new position will be limited between the minimum and maximum
     * allowed heights.
     *
     * @param position_m The new position in meters.
     * @param velocity_mps New velocity in meters per second.
     */
    public final void setState(final double position_m, final double velocity_mps) {
        setState(VecBuilder.fill(Math.clamp(position_m, minHeight_m, maxHeight_m), velocity_mps));
    }

    /**
     * Returns whether the elevator would hit the lower limit.
     *
     * @param elevatorHeight_m The elevator height.
     * @return Whether the elevator would hit the lower limit.
     */
    public boolean wouldHitLowerLimit(final double elevatorHeight_m) {
        return elevatorHeight_m <= minHeight_m;
    }

    /**
     * Returns whether the elevator would hit the upper limit.
     *
     * @param elevatorHeight_m The elevator height.
     * @return Whether the elevator would hit the upper limit.
     */
    public boolean wouldHitUpperLimit(final double elevatorHeight_m) {
        return elevatorHeight_m >= maxHeight_m;
    }

    /**
     * Returns whether the elevator has hit the lower limit.
     *
     * @return Whether the elevator has hit the lower limit.
     */
    public boolean hasHitLowerLimit() {
        return wouldHitLowerLimit(getPosition_m());
    }

    /**
     * Returns whether the elevator has hit the upper limit.
     *
     * @return Whether the elevator has hit the upper limit.
     */
    public boolean hasHitUpperLimit() {
        return wouldHitUpperLimit(getPosition_m());
    }

    /**
     * Returns the position of the elevator.
     *
     * @return The position of the elevator.
     */
    public double getPosition_m() {
        return getOutput(0);
    }

    /**
     * Returns the velocity of the elevator.
     *
     * @return The velocity of the elevator.
     */
    public double getVelocity_mps() {
        return getOutput(1);
    }

    /**
     * Returns the elevator current draw.
     *
     * @return The elevator current draw.
     */
    public double getCurrentDraw_A() {
        // I = V / R - omega / (Kv * R)
        // Reductions are greater than 1, so a reduction of 10:1 would mean the motor is
        // spinning 10x faster than the output
        // v = r w, so w = v/r
        final double kA = 1 / m_plant.getB().get(1, 0);
        final double kV = -m_plant.getA().get(1, 1) * kA;
        final double motorVelocity_rad_per_s = m_x.get(1, 0) * kV * gearbox.Kv;
        final double appliedVoltage_V = m_u.get(0, 0);
        return gearbox.getCurrent(motorVelocity_rad_per_s, appliedVoltage_V)
                * Math.signum(appliedVoltage_V);
    }

    /**
     * Sets the input voltage for the elevator, clamped to the battery voltage.
     *
     * @param voltage_V The input voltage.
     */
    public void setInputVoltage(final double voltage_V) {
        setInput(voltage_V);
        clampInput(RobotController.getBatteryVoltage());
    }

    /**
     * Updates the state of the elevator.
     *
     * @param currentXhat The current state estimate.
     * @param u The system inputs (voltage).
     * @param dt_s The time difference between controller updates.
     */
    @Override
    protected Matrix<N2, N1> updateX(
            final Matrix<N2, N1> currentXhat, final Matrix<N1, N1> u, final double dt_s) {
        // Calculate updated x-hat from Runge-Kutta.
        final var updatedXhat =
                NumericalIntegration.rkdp(
                        (x, _u) -> {
                            Matrix<N2, N1> xdot =
                                    m_plant.getA().times(x).plus(m_plant.getB().times(_u));
                            if (simulateGravity) {
                                final double angle_rad =
                                        angleFromHorizontalSupplier_rad.getAsDouble();
                                final double gravity_mps_sq = -9.8 * Math.sin(angle_rad);
                                xdot = xdot.plus(VecBuilder.fill(0, gravity_mps_sq));
                            }
                            return xdot;
                        },
                        currentXhat,
                        u,
                        dt_s);

        // We check for collisions after updating x-hat.
        if (wouldHitLowerLimit(updatedXhat.get(0, 0))) {
            return VecBuilder.fill(minHeight_m, 0);
        }
        if (wouldHitUpperLimit(updatedXhat.get(0, 0))) {
            return VecBuilder.fill(maxHeight_m, 0);
        }
        return updatedXhat;
    }
}
