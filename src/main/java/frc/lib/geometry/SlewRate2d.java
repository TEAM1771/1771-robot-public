package frc.lib.geometry;

import frc.lib.control.DeltaTime;
import org.wpilib.math.geometry.Rotation2d;

/**
 * 2D slew-rate limiting for linear velocity, with separate limits for speeding up and slowing down.
 *
 * <p>The change in velocity is split into a component along the current direction of travel and a
 * perpendicular component. Slowing down along the direction of travel uses the deceleration limit;
 * everything else uses the acceleration limit.
 */
public final class SlewRate2d {
    /** At or below this speed, there is no clear direction of travel to split along. */
    private static final double STOPPED_SPEED__mps = 0.01;

    private SlewRate2d() {}

    private static Velocity2d limit(
            final Velocity2d currentVelocity,
            final Velocity2d targetVelocity,
            final double maxVelocityIncrease_mps,
            final double maxVelocityDecrease_mps) {
        Velocity2d deltaVelocity = targetVelocity.minus(currentVelocity);
        final double currentSpeed_mps = currentVelocity.getSpeed_mps();

        if (currentSpeed_mps <= STOPPED_SPEED__mps) {
            return currentVelocity.plus(clampMagnitude(deltaVelocity, maxVelocityIncrease_mps));
        }

        final Velocity2d travelDirection = currentVelocity.times(1 / currentSpeed_mps);
        final double parallelDeltaSpeed_mps =
                (deltaVelocity.vx_mps * travelDirection.vx_mps)
                        + (deltaVelocity.vy_mps * travelDirection.vy_mps);

        if (parallelDeltaSpeed_mps < 0) {
            final Velocity2d parallelDeltaVelocity = travelDirection.times(parallelDeltaSpeed_mps);
            final Velocity2d perpendicularDeltaVelocity =
                    deltaVelocity.minus(parallelDeltaVelocity);

            deltaVelocity =
                    clampMagnitude(parallelDeltaVelocity, maxVelocityDecrease_mps)
                            .plus(
                                    clampMagnitude(
                                            perpendicularDeltaVelocity, maxVelocityIncrease_mps));
        } else {
            deltaVelocity = clampMagnitude(deltaVelocity, maxVelocityIncrease_mps);
        }

        return currentVelocity.plus(deltaVelocity);
    }

    private static Velocity2d clampMagnitude(final Velocity2d velocity, final double maxSpeed_mps) {
        if (velocity.getSpeed_mps() <= maxSpeed_mps) {
            return velocity;
        }

        final Rotation2d direction = velocity.getDirection();
        return new Velocity2d(maxSpeed_mps * direction.getCos(), maxSpeed_mps * direction.getSin());
    }

    /**
     * Slew-rate limiter that measures the time between calls instead of assuming a fixed period.
     */
    public static class VariableDT {
        private Velocity2d currentVelocity;
        private double maxAcceleration_mps_sq;
        private double maxDeceleration_mps_sq;
        private final DeltaTime deltaTime = new DeltaTime();

        /**
         * @param maxAcceleration_mps_sq limit for speeding up or changing direction
         * @param maxDeceleration_mps_sq limit for slowing down along the current direction of
         *     travel
         * @param startVelocity initial velocity
         */
        public VariableDT(
                final double maxAcceleration_mps_sq,
                final double maxDeceleration_mps_sq,
                final Velocity2d startVelocity) {
            this.maxAcceleration_mps_sq = maxAcceleration_mps_sq;
            this.maxDeceleration_mps_sq = maxDeceleration_mps_sq;
            this.currentVelocity = startVelocity;
        }

        /** Returns the most recent limited velocity. */
        public Velocity2d get() {
            return currentVelocity;
        }

        /**
         * Moves the limited velocity toward {@code targetVelocity} by at most what the limits allow
         * since the last call. The first call after construction assumes one default period has
         * passed.
         *
         * @param targetVelocity desired velocity
         * @return limited velocity
         */
        public Velocity2d calculate(final Velocity2d targetVelocity) {
            final double dt_s = deltaTime.get_s();

            currentVelocity =
                    limit(
                            currentVelocity,
                            targetVelocity,
                            maxAcceleration_mps_sq * dt_s,
                            maxDeceleration_mps_sq * dt_s);
            return currentVelocity;
        }

        /** Jumps the limited velocity to {@code newVelocity} and restarts timing. */
        public void override(final Velocity2d newVelocity) {
            currentVelocity = newVelocity;
            deltaTime.get_s();
        }

        /** Changes the acceleration and deceleration limits. */
        public void setMaxAcceleration(
                final double maxAcceleration_mps_sq, final double maxDeceleration_mps_sq) {
            this.maxAcceleration_mps_sq = maxAcceleration_mps_sq;
            this.maxDeceleration_mps_sq = maxDeceleration_mps_sq;
        }
    }
}
