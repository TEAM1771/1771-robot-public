package frc.robot.mechanisms.swerve;

import static frc.robot.mechanisms.swerve.SwerveConstants.Inner.*;

import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.loop.IOMechanism;
import frc.lib.mode.RobotMode;
import frc.lib.utils.AllianceUtils;
import frc.robot.mechanisms.swerve.SwerveIO.SwerveDriveState;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;

public class Swerve extends IOMechanism {
    private final RobotMode robotMode;

    private final SwerveIO io;
    private final SwerveIOInputsAutoLogged inputs = new SwerveIOInputsAutoLogged();
    private final ModuleIOInputsAutoLogged[] moduleInputs =
            Stream.generate(ModuleIOInputsAutoLogged::new)
                    .limit(MODULE_COUNT)
                    .toArray(ModuleIOInputsAutoLogged[]::new);

    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(
                    Arrays.stream(MODULE_CONSTANTS)
                            .map(constants ->
                                    new Translation2d(constants.LocationX, constants.LocationY))
                            .toArray(Translation2d[]::new));
    private final SwerveDrivePoseEstimator replayPoseEstimator =
            new SwerveDrivePoseEstimator(
                    kinematics,
                    Rotation2d.ZERO,
                    Stream.generate(SwerveModulePosition::new)
                            .limit(MODULE_COUNT)
                            .toArray(SwerveModulePosition[]::new),
                    Pose2d.ZERO,
                    ODOMETRY_STD_DEVS__m_m_rad,
                    VISION_STD_DEVS__m_m_rad);
    private boolean replayEstimatorInitialized = false;

    private boolean stateValidLastLoop = false;
    private final List<Consumer<SwerveDriveState>> onStateValidCallbacks = new ArrayList<>();

    private Rotation2d appliedForwardDirection;

    private final LinearFilter odometryPeriodFilter = LinearFilter.movingAverage(20);
    private final TimeInterpolatableBuffer<Pose2d> poseBuffer =
            TimeInterpolatableBuffer.createBuffer(ODOMETRY_BUFFER_HISTORY__s);

    private SwerveState currentState = SwerveState.Preset.IDLE;
    private boolean currentStateNeedsEnter = false;

    public Swerve(final RobotMode robotMode) {
        this.robotMode = Objects.requireNonNull(robotMode, "robotMode must not be null");

        this.io =
                switch (robotMode) {
                    case REAL -> new SwerveIOReal();
                    case SIM -> new SwerveIOSim();
                    case REPLAY, DISABLED -> new SwerveIOBlank();
                };
    }

    @Override
    public void updateInputs() {
        io.updateInputs(inputs, moduleInputs);
        Logger.processInputs(LOG_KEY, inputs);
        for (int i = 0; i < moduleInputs.length; i++) {
            Logger.processInputs(LOG_KEY + "/" + MODULE_NAMES[i], moduleInputs[i]);
        }
    }

    @Override
    public void processOutputs() {
        final double processOutputsStart_s = Timer.getMonotonicTimestamp();

        updateOdometry();
        updateStateValidCallbacks();
        updateOperatorForwardDirection();

        final SwerveState.DriveContext context = getContext();
        if (RobotState.isDisabled()) {
            currentStateNeedsEnter = true;
        } else if (currentStateNeedsEnter) {
            currentState.enter(context);
            currentStateNeedsEnter = false;
        }

        final SwerveRequest request = currentState.update(context);
        if (request != null) {
            applyRequest(request);
        }

        Logger.recordOutput(LOG_KEY + "/CurrentState", currentState.toString());

        logOutputs();
        Logger.recordOutput(
                LOG_KEY + "/ProcessOutputsDuration_ms",
                UnitConversions.secondsToMilliseconds(
                        Timer.getMonotonicTimestamp() - processOutputsStart_s));
    }

    public void setDesiredState(final SwerveState state) {
        Objects.requireNonNull(state, "state must not be null");
        if (state.equals(currentState)) {
            return;
        }

        currentState = state;
        currentStateNeedsEnter = true;
    }

    public SwerveState getCurrentState() {
        return currentState;
    }

    void applyRequest(final SwerveRequest request) {
        io.setControl(request);
    }

    public Pose2d getPose() {
        if (isReestimatingPose()) {
            return replayPoseEstimator.getEstimatedPosition();
        }
        return getState().getPose();
    }

    public Optional<Pose2d> getPose(final double atTimestamp_s) {
        return poseBuffer.getSample(atTimestamp_s);
    }

    public void resetPose(final Pose2d pose) {
        if (isReestimatingPose()) {
            replayPoseEstimator.resetPose(pose);
        }
        io.resetPose(pose);
    }

    public void addVisionMeasurement(
            final Pose2d visionRobotPose,
            final double monotonicTimestamp_s,
            final Matrix<N3, N1> visionMeasurementStdDevs) {
        final double ctreTimestamp_s = monotonicToCtreTime_s(monotonicTimestamp_s);
        if (isReestimatingPose()) {
            replayPoseEstimator.addVisionMeasurement(
                    visionRobotPose, ctreTimestamp_s, visionMeasurementStdDevs);
        }

        io.addVisionMeasurement(visionRobotPose, ctreTimestamp_s, visionMeasurementStdDevs);
    }

    public SwerveDriveState getState() {
        // DISABLED has no drivetrain, so its state is never valid
        if (!inputs.stateValid && robotMode != RobotMode.DISABLED) {
            DriverStationErrors.reportError("Tried to read invalid SwerveDriveState", true);
        }

        return inputs.state;
    }

    public void onStateValid(final Consumer<SwerveDriveState> callback) {
        if (inputs.stateValid) {
            callback.accept(getState());
        } else {
            onStateValidCallbacks.add(callback);
        }
    }

    public Rotation2d getRoll() {
        return Rotation2d.fromDegrees(inputs.gyroRoll_deg);
    }

    public Rotation2d getPitch() {
        return Rotation2d.fromDegrees(inputs.gyroPitch_deg);
    }

    public Rotation2d getYaw() {
        return getPose().getRotation();
    }

    public Rotation3d getRotation3d() {
        return new Rotation3d(
                UnitConversions.degreesToRadians(inputs.gyroRoll_deg),
                UnitConversions.degreesToRadians(inputs.gyroPitch_deg),
                getYaw().getRadians());
    }

    public ChassisVelocities getRobotRelativeVelocities() {
        return getState().Velocity;
    }

    public ChassisVelocities getFieldRelativeVelocities() {
        return getRobotRelativeVelocities().toFieldRelative(getYaw());
    }

    public SwerveModuleVelocity[] getModuleVelocities() {
        return getState().ModuleVelocities;
    }

    public SwerveModuleVelocity[] getModuleTargets() {
        return getState().ModuleTargets;
    }

    public SwerveModulePosition[] getModulePositions() {
        return getState().ModulePositions;
    }

    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }

    public Pose3d estimatePose3d(final Pose2d pose2d, final Rotation3d gyroRotation) {
        return new Pose3d(pose2d)
                .plus(
                        new Twist3d(
                                        0,
                                        0,
                                        Math.abs(gyroRotation.getY()) * WHEEL_BASE__m * 0.5,
                                        0,
                                        gyroRotation.getY(),
                                        0)
                                .exp())
                .plus(
                        new Twist3d(
                                        0,
                                        0,
                                        Math.abs(gyroRotation.getX()) * TRACK_WIDTH__m * 0.5,
                                        gyroRotation.getX(),
                                        0,
                                        0)
                                .exp());
    }

    private SwerveState.DriveContext getContext() {
        return new SwerveState.DriveContext(
                getPose(),
                getRobotRelativeVelocities(),
                getFieldRelativeVelocities(),
                getRobotRelativeVelocities()
                        .toFieldRelative(getYaw().minus(appliedForwardDirection)));
    }

    private void updateOperatorForwardDirection() {
        if (appliedForwardDirection == null || RobotState.isDisabled()) {
            final Rotation2d forwardDirection = AllianceUtils.getForwardDirection();

            if (!forwardDirection.equals(appliedForwardDirection)) {
                io.setOperatorForwardDirectionCustom(forwardDirection);
                appliedForwardDirection = forwardDirection;
            }
        }
    }

    private void logOutputs() {
        final Pose2d robotPose = getPose();
        final ChassisVelocities robotRelativeVelocities = getRobotRelativeVelocities();

        Logger.recordOutput(
                LOG_KEY + "/LinearSpeed_mps",
                Math.hypot(robotRelativeVelocities.vx, robotRelativeVelocities.vy));
        Logger.recordOutput(LOG_KEY + "/RobotRelativeChassisVelocities", robotRelativeVelocities);
        Logger.recordOutput(
                LOG_KEY + "/FieldRelativeChassisVelocities", getFieldRelativeVelocities());

        Logger.recordOutput(LOG_KEY + "/ModuleTargets", getModuleTargets());
        Logger.recordOutput(LOG_KEY + "/ModuleVelocities", getModuleVelocities());

        Logger.recordOutput(ODOMETRY_LOG_KEY + "/Robot2d", robotPose);
        Logger.recordOutput(
                ODOMETRY_LOG_KEY + "/Robot3d", estimatePose3d(robotPose, getRotation3d()));
    }

    private boolean isReestimatingPose() {
        return robotMode == RobotMode.REPLAY && REPLAY_REESTIMATES_POSE;
    }

    private double monotonicToCtreTime_s(final double time_s) {
        return (inputs.ctreTime_s - inputs.monotonicTime_s) + time_s;
    }

    private double ctreToMonotonicTime_s(final double time_s) {
        return (inputs.monotonicTime_s - inputs.ctreTime_s) + time_s;
    }

    private void updateOdometry() {
        double odometryUpdatePeriod_s = 0;
        if (isReestimatingPose()) {
            final double reestimationStart_s = Timer.getMonotonicTimestamp();

            final SwerveDriveState[] states = inputs.states;
            if (!replayEstimatorInitialized && states.length != 0) {
                final SwerveDriveState oldestState = states[0];
                replayPoseEstimator.resetPosition(
                        oldestState.RawHeading, oldestState.ModulePositions, oldestState.getPose());
                replayEstimatorInitialized = true;
            }

            for (final SwerveDriveState state : states) {
                odometryUpdatePeriod_s = odometryPeriodFilter.calculate(state.OdometryPeriod);
                poseBuffer.addSample(
                        ctreToMonotonicTime_s(state.Timestamp),
                        replayPoseEstimator.updateWithTime(
                                state.Timestamp, state.RawHeading, state.ModulePositions));
            }

            Logger.recordOutput(
                    ODOMETRY_LOG_KEY + "/PoseReestimationDuration_ms",
                    UnitConversions.secondsToMilliseconds(
                            Timer.getMonotonicTimestamp() - reestimationStart_s));
        } else {
            for (final SwerveDriveState state : inputs.states) {
                odometryUpdatePeriod_s = odometryPeriodFilter.calculate(state.OdometryPeriod);
                poseBuffer.addSample(ctreToMonotonicTime_s(state.Timestamp), state.getPose());
            }
        }

        Logger.recordOutput(ODOMETRY_LOG_KEY + "/OdometryUpdatePeriod_s", odometryUpdatePeriod_s);
    }

    private void updateStateValidCallbacks() {
        final boolean stateValid = inputs.stateValid;
        if (!stateValidLastLoop && stateValid) {
            final SwerveDriveState state = getState();
            for (final Consumer<SwerveDriveState> callback : onStateValidCallbacks) {
                callback.accept(state);
            }

            onStateValidCallbacks.clear();
        }

        stateValidLastLoop = stateValid;
    }
}
