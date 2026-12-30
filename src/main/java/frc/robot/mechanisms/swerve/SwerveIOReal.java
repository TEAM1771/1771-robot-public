package frc.robot.mechanisms.swerve;

import static frc.robot.mechanisms.swerve.SwerveConstants.Inner.*;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.utils.StatusSignals;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.util.container.CircularBuffer;

class SwerveIOReal implements SwerveIO {
    private final Lock bufferLock = new ReentrantLock();
    private int bufferMaxSize;
    private int bufferOverflowCount;
    // Double-buffered: the odometry thread appends to the incoming buffer, and each loop swaps it
    // with the empty spare under the lock, then drains the filled one outside the lock.
    private CircularBuffer<SwerveDrivetrain.SwerveDriveState> incomingStateBuffer;
    private CircularBuffer<SwerveDrivetrain.SwerveDriveState> spareStateBuffer;

    protected final SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2> drivetrain;
    private final SwerveModuleIO[] modules;

    private final StatusSignal<Angle> gyroRoll;
    private final StatusSignal<Angle> gyroPitch;
    private final StatusSignal<Angle> gyroYaw;

    SwerveIOReal() {
        incomingStateBuffer = new CircularBuffer<>(ODOMETRY_BUFFER_SIZE);
        spareStateBuffer = new CircularBuffer<>(ODOMETRY_BUFFER_SIZE);
        drivetrain =
                new SwerveDrivetrain<>(
                        TalonFX::new,
                        TalonFX::new,
                        CANcoder::new,
                        Pigeon2::new,
                        DRIVETRAIN_CONSTANTS,
                        ODOMETRY_FREQUENCY__Hz,
                        ODOMETRY_STD_DEVS__m_m_rad,
                        VISION_STD_DEVS__m_m_rad,
                        MODULE_CONSTANTS);

        final SwerveModule<TalonFX, TalonFX, CANcoder>[] swerveModules = drivetrain.getModules();
        modules = new SwerveModuleIO[swerveModules.length];
        for (int i = 0; i < modules.length; i++) {
            modules[i] = new SwerveModuleIO(i, swerveModules[i]);
        }

        final Pigeon2 pigeon2 = drivetrain.getPigeon();
        gyroRoll = pigeon2.getRoll(false);
        gyroPitch = pigeon2.getPitch(false);
        gyroYaw = pigeon2.getYaw(false);

        drivetrain.registerTelemetry(state -> {
            bufferLock.lock();
            try {
                incomingStateBuffer.addLast(state.clone());
                bufferMaxSize = Math.max(bufferMaxSize, incomingStateBuffer.size());
                if (incomingStateBuffer.size() >= ODOMETRY_BUFFER_SIZE) {
                    bufferOverflowCount++;
                }
            } finally {
                bufferLock.unlock();
            }
        });

        StatusSignals.register(pigeon2.getNetwork(), gyroRoll, gyroPitch, gyroYaw);
    }

    @Override
    public void updateInputs(final SwerveIOInputs inputs, final ModuleIOInputs[] moduleIOInputs) {
        if (moduleIOInputs.length != modules.length) {
            throw new IllegalArgumentException(
                    "Expected " + modules.length + " module inputs, got " + moduleIOInputs.length);
        }

        final int maxSize;
        final int overflowCount;
        final CircularBuffer<SwerveDrivetrain.SwerveDriveState> filledBuffer;
        bufferLock.lock();
        try {
            maxSize = bufferMaxSize;
            bufferMaxSize = 0;
            overflowCount = bufferOverflowCount;
            bufferOverflowCount = 0;

            filledBuffer = incomingStateBuffer;
            incomingStateBuffer = spareStateBuffer;
            spareStateBuffer = filledBuffer;
        } finally {
            bufferLock.unlock();
        }

        final int stateCount = filledBuffer.size();
        final SwerveDriveState[] states = new SwerveDriveState[stateCount];
        for (int i = 0; i < stateCount; i++) {
            states[i] = new SwerveDriveState(filledBuffer.removeFirst());
        }

        inputs.bufferMaxSize = maxSize;
        inputs.bufferOverflowCount = overflowCount;
        inputs.stateValid = stateCount > 0;
        if (inputs.stateValid) {
            inputs.state = states[stateCount - 1];
        }
        inputs.states = states;
        inputs.gyroRoll_deg = gyroRoll.getValueAsDouble();
        inputs.gyroPitch_deg = gyroPitch.getValueAsDouble();
        inputs.gyroYaw_deg = gyroYaw.getValueAsDouble();
        inputs.monotonicTime_s = Timer.getMonotonicTimestamp();
        inputs.ctreTime_s = Utils.getCurrentTimeSeconds();

        for (int i = 0; i < modules.length; i++) {
            modules[i].updateInputs(moduleIOInputs[i]);
        }
    }

    @Override
    public void setControl(final SwerveRequest request) {
        drivetrain.setControl(request);
    }

    @Override
    public void resetPose(final Pose2d pose) {
        drivetrain.resetPose(pose);
    }

    @Override
    public void addVisionMeasurement(
            final Pose2d visionRobotPose,
            final double ctreTimestamp_s,
            final Matrix<N3, N1> visionMeasurementStdDevs) {
        drivetrain.addVisionMeasurement(visionRobotPose, ctreTimestamp_s, visionMeasurementStdDevs);
    }

    @Override
    public void setOperatorForwardDirectionCustom(final Rotation2d forwardDirection) {
        drivetrain.setOperatorForwardDirectionCustom(forwardDirection);
    }
}
