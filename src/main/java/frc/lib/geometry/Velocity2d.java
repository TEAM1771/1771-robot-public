package frc.lib.geometry;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.MathUtil;

/**
 * Immutable 2D linear velocity used by {@link SlewRate2d}. Arithmetic methods return new instances.
 */
public class Velocity2d {
    private static final double EPSILON__mps = 0.001;

    public final double vx_mps;
    public final double vy_mps;

    public Velocity2d(final double vx_mps, final double vy_mps) {
        this.vx_mps = vx_mps;
        this.vy_mps = vy_mps;
    }

    /** Returns the magnitude of this velocity. */
    public double getSpeed_mps() {
        return Math.hypot(vx_mps, vy_mps);
    }

    /** Returns the direction of travel; zero when the velocity is zero. */
    public Rotation2d getDirection() {
        return Rotation2d.fromRadians(Math.atan2(vy_mps, vx_mps));
    }

    public Velocity2d plus(final Velocity2d other) {
        return new Velocity2d(vx_mps + other.vx_mps, vy_mps + other.vy_mps);
    }

    public Velocity2d minus(final Velocity2d other) {
        return new Velocity2d(vx_mps - other.vx_mps, vy_mps - other.vy_mps);
    }

    /** Returns this velocity scaled by a scalar. */
    public Velocity2d times(final double scalar) {
        return new Velocity2d(vx_mps * scalar, vy_mps * scalar);
    }

    /** Returns whether both components are within a small tolerance of {@code other}'s. */
    public boolean isNear(final Velocity2d other) {
        return MathUtil.isNear(vx_mps, other.vx_mps, EPSILON__mps)
                && MathUtil.isNear(vy_mps, other.vy_mps, EPSILON__mps);
    }
}
