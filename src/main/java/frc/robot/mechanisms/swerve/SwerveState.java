package frc.robot.mechanisms.swerve;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import frc.lib.geometry.SlewRate2d;
import frc.lib.geometry.Velocity2d;
import frc.robot.mechanisms.swerve.SwerveConstants.Inner.Teleop;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.UnitConversions;

public sealed interface SwerveState {
    /**
     * Runs when this state starts while the robot is enabled, and again each time the robot is
     * re-enabled.
     */
    default void enter(final DriveContext context) {}

    SwerveRequest update(final DriveContext context);

    record DriveContext(
            Pose2d pose,
            ChassisVelocities robotRelativeVelocities,
            ChassisVelocities fieldRelativeVelocities,
            ChassisVelocities operatorRelativeVelocities) {}

    enum None implements SwerveState {
        INSTANCE;

        @Override
        public SwerveRequest update(final DriveContext context) {
            return null;
        }

        @Override
        public String toString() {
            return "NONE";
        }
    }

    enum Preset implements SwerveState {
        HOLD_STOP(
                new SwerveRequest.RobotCentric()
                        .withDriveRequestType(DriveRequestType.Velocity)
                        .withVelocityX(0)
                        .withVelocityY(0)
                        .withRotationalRate(0)),
        X_LOCK(
                new SwerveRequest.SwerveDriveBrake()
                        .withDriveRequestType(DriveRequestType.Velocity)),
        IDLE(new SwerveRequest.Idle());

        private final SwerveRequest request;

        Preset(final SwerveRequest request) {
            this.request = request;
        }

        @Override
        public SwerveRequest update(final DriveContext context) {
            return request;
        }
    }

    final class TeleopDrive implements SwerveState {
        private final DoubleSupplier xInputSupplier;
        private final DoubleSupplier yInputSupplier;
        private final DoubleSupplier rotationInputSupplier;

        private final SwerveRequest.FieldCentric fieldCentricOpenLoopRequest =
                new SwerveRequest.FieldCentric()
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
                        .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective);

        private boolean speedCapped = false;
        private boolean limitersNeedSeed = true;
        private final SlewRate2d.VariableDT linearSlewRateLimiter =
                new SlewRate2d.VariableDT(
                        Teleop.Capped.MAX_LINEAR_ACCELERATION__mps_sq,
                        Teleop.Capped.MAX_LINEAR_DECELERATION__mps_sq,
                        new Velocity2d(0, 0));
        private final SlewRateLimiter angularSlewRateLimiter =
                new SlewRateLimiter(
                        UnitConversions.rotationsToRadians(
                                Teleop.Capped.MAX_ANGULAR_ACCELERATION__tps_sq));

        public TeleopDrive(
                final DoubleSupplier xInputSupplier,
                final DoubleSupplier yInputSupplier,
                final DoubleSupplier rotationInputSupplier) {
            this.xInputSupplier =
                    Objects.requireNonNull(xInputSupplier, "xInputSupplier must not be null");
            this.yInputSupplier =
                    Objects.requireNonNull(yInputSupplier, "yInputSupplier must not be null");
            this.rotationInputSupplier =
                    Objects.requireNonNull(
                            rotationInputSupplier, "rotationInputSupplier must not be null");
        }

        public void setSpeedCapped(final boolean speedCapped) {
            if (speedCapped && !this.speedCapped) {
                limitersNeedSeed = true;
            }
            this.speedCapped = speedCapped;
        }

        public boolean isSpeedCapped() {
            return speedCapped;
        }

        @Override
        public void enter(final DriveContext context) {
            limitersNeedSeed = true;
        }

        @Override
        public SwerveRequest update(final DriveContext context) {
            if (limitersNeedSeed) {
                seedLimiters(context.operatorRelativeVelocities());
                limitersNeedSeed = false;
            }

            final ChassisVelocities velocities = getVelocities();

            return fieldCentricOpenLoopRequest
                    .withVelocityX(velocities.vx)
                    .withVelocityY(velocities.vy)
                    .withRotationalRate(velocities.omega);
        }

        @Override
        public String toString() {
            return "TELEOP";
        }

        private void seedLimiters(final ChassisVelocities operatorVelocities) {
            linearSlewRateLimiter.override(
                    new Velocity2d(operatorVelocities.vx, operatorVelocities.vy));
            angularSlewRateLimiter.reset(operatorVelocities.omega);
        }

        private ChassisVelocities getVelocities() {
            double xInput =
                    MathUtil.applyDeadband(
                            -xInputSupplier.getAsDouble(), Teleop.TRANSLATION_DEADBAND);
            double yInput =
                    MathUtil.applyDeadband(
                            -yInputSupplier.getAsDouble(), Teleop.TRANSLATION_DEADBAND);
            final double rotationInput =
                    MathUtil.applyDeadband(
                            -rotationInputSupplier.getAsDouble(), Teleop.ROTATION_DEADBAND);

            // Curve the stick's magnitude, not each axis, so diagonal inputs keep their direction
            double magnitude = Math.hypot(xInput, yInput);

            if (magnitude > 1.0) {
                xInput /= magnitude;
                yInput /= magnitude;
                magnitude = 1.0;
            }

            final double curvedMagnitude =
                    MathUtil.copyDirectionPow(magnitude, Teleop.INPUT_EXPONENT);
            final double curveScale = magnitude == 0 ? 0 : curvedMagnitude / magnitude;
            final double curvedXInput = curveScale * xInput;
            final double curvedYInput = curveScale * yInput;
            final double curvedRotationInput =
                    MathUtil.copyDirectionPow(rotationInput, Teleop.INPUT_EXPONENT);

            final double maxLinearSpeed_mps =
                    speedCapped
                            ? Teleop.Capped.MAX_LINEAR_SPEED__mps
                            : Teleop.MAX_LINEAR_SPEED__mps;
            final double maxAngularSpeed_tps =
                    speedCapped
                            ? Teleop.Capped.MAX_ANGULAR_SPEED__tps
                            : Teleop.MAX_ANGULAR_SPEED__tps;

            double xVelocity_mps = maxLinearSpeed_mps * curvedXInput;
            double yVelocity_mps = maxLinearSpeed_mps * curvedYInput;
            double angularVelocity_tps = maxAngularSpeed_tps * curvedRotationInput;

            if (speedCapped) {
                final Velocity2d limitedVelocity =
                        linearSlewRateLimiter.calculate(
                                new Velocity2d(xVelocity_mps, yVelocity_mps));

                xVelocity_mps = limitedVelocity.vx_mps;
                yVelocity_mps = limitedVelocity.vy_mps;
                angularVelocity_tps =
                        UnitConversions.radiansToRotations(
                                angularSlewRateLimiter.calculate(
                                        UnitConversions.rotationsToRadians(angularVelocity_tps)));
            }

            return new ChassisVelocities(
                    xVelocity_mps,
                    yVelocity_mps,
                    UnitConversions.rotationsToRadians(angularVelocity_tps));
        }
    }
}
