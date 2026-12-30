package frc.robot.mechanisms.swerve;

import static frc.robot.mechanisms.swerve.SwerveConstants.Inner.*;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.io.cancoder.CANcoderInputs;
import frc.lib.io.cancoder.CANcoderSignals;
import frc.lib.io.motor.MotorInputs;
import frc.lib.io.motor.MotorSignals;
import java.nio.ByteBuffer;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.util.struct.Struct;
import org.wpilib.util.struct.StructSerializable;

@GenerateBlank
public interface SwerveIO {
    @AutoLog
    class SwerveIOInputs {
        public boolean stateValid = false;
        public int bufferMaxSize = 0;
        public int bufferOverflowCount = 0;
        public SwerveDriveState state = SwerveDriveState.EMPTY;
        public SwerveDriveState[] states = new SwerveDriveState[0];

        public double gyroRoll_deg = 0;
        public double gyroPitch_deg = 0;
        public double gyroYaw_deg = 0;

        public double monotonicTime_s = 0;
        public double ctreTime_s = 0;
    }

    @AutoLog
    class ModuleIOInputs {
        public int index = 0;

        public MotorInputs driveMotor = MotorInputs.EMPTY;
        public MotorInputs steerMotor = MotorInputs.EMPTY;
        public CANcoderInputs encoder = CANcoderInputs.EMPTY;
    }

    /**
     * Reads one module's motors and CANcoder. All three use unmanaged signals ({@link
     * MotorSignals#unmanaged}, {@link CANcoderSignals#unmanaged}): CTRE's drivetrain sets their
     * rates for its odometry thread and CANcoder fusion.
     */
    class SwerveModuleIO {
        private final int index;
        private final MotorSignals driveSignals;
        private final MotorSignals steerSignals;
        private final CANcoderSignals encoderSignals;

        SwerveModuleIO(final int index, final SwerveModule<TalonFX, TalonFX, CANcoder> module) {
            this.index = index;
            this.driveSignals = MotorSignals.unmanaged(module.getDriveMotor());
            this.steerSignals = MotorSignals.unmanaged(module.getSteerMotor());
            this.encoderSignals = CANcoderSignals.unmanaged(module.getEncoder());
        }

        public void updateInputs(final ModuleIOInputs inputs) {
            inputs.index = index;
            inputs.driveMotor = driveSignals.read();
            inputs.steerMotor = steerSignals.read();
            inputs.encoder = encoderSignals.read();
        }
    }

    class SwerveDriveState extends SwerveDrivetrain.SwerveDriveState implements StructSerializable {
        // AdvantageKit finds this field by reflection to log and replay this class, so it must stay
        // public, static, and named "struct".
        @SuppressWarnings("unused")
        public static final SwerveDriveStateStruct struct = new SwerveDriveStateStruct();

        public static final SwerveDriveState EMPTY = new SwerveDriveState();

        private SwerveDriveState() {
            super(MODULE_COUNT);
        }

        public SwerveDriveState(final SwerveDrivetrain.SwerveDriveState state) {
            super(state.ModulePositions.length);
            this.Pose = state.Pose;
            this.Velocity = state.Velocity;
            this.ModuleVelocities = state.ModuleVelocities;
            this.ModuleTargets = state.ModuleTargets;
            this.ModulePositions = state.ModulePositions;
            this.RawHeading = state.RawHeading;
            this.Timestamp = state.Timestamp;
            this.OdometryPeriod = state.OdometryPeriod;
            this.SuccessfulDaqs = state.SuccessfulDaqs;
            this.FailedDaqs = state.FailedDaqs;
        }

        Pose2d getPose() {
            return Pose;
        }

        public static final class SwerveDriveStateStruct implements Struct<SwerveDriveState> {
            @Override
            public Class<SwerveDriveState> getTypeClass() {
                return SwerveDriveState.class;
            }

            @Override
            public String getTypeName() {
                // Kept stable so existing logs still decode.
                return "Swerve.SwerveDriveState";
            }

            @Override
            public int getSize() {
                return Pose2d.struct.getSize() // Pose
                        + ChassisVelocities.struct.getSize() // Speeds
                        + (MODULE_COUNT * SwerveModuleVelocity.struct.getSize()) // Module states
                        + (MODULE_COUNT * SwerveModuleVelocity.struct.getSize()) // Module targets
                        + (MODULE_COUNT * SwerveModulePosition.struct.getSize()) // Module positions
                        + Rotation2d.struct.getSize() // RawHeading
                        + DOUBLE_SIZE // Timestamp
                        + DOUBLE_SIZE // OdometryPeriod
                        + INT32_SIZE // SuccessfulDaqs
                        + INT32_SIZE; // FailedDaqs
            }

            @Override
            public String getSchema() {
                return "Pose2d Pose; ChassisVelocities Speeds; SwerveModuleVelocity ModuleStates["
                        + MODULE_COUNT
                        + "];"
                        + "SwerveModuleVelocity ModuleTargets["
                        + MODULE_COUNT
                        + "];"
                        + "SwerveModulePosition ModulePositions["
                        + MODULE_COUNT
                        + "];"
                        + "Rotation2d RawHeading; double Timestamp; double OdometryPeriod; int32 SuccessfulDaqs;"
                        + "int32 FailedDaqs";
            }

            @Override
            public Struct<?>[] getNested() {
                return new Struct<?>[] {
                    Pose2d.struct,
                    ChassisVelocities.struct,
                    SwerveModuleVelocity.struct,
                    SwerveModulePosition.struct,
                    Rotation2d.struct
                };
            }

            @Override
            public SwerveDriveState unpack(final ByteBuffer bb) {
                final SwerveDriveState state = new SwerveDriveState();
                state.Pose = Pose2d.struct.unpack(bb);
                state.Velocity = ChassisVelocities.struct.unpack(bb);

                for (int i = 0; i < MODULE_COUNT; i++) {
                    state.ModuleVelocities[i] = SwerveModuleVelocity.struct.unpack(bb);
                }

                for (int i = 0; i < MODULE_COUNT; i++) {
                    state.ModuleTargets[i] = SwerveModuleVelocity.struct.unpack(bb);
                }

                for (int i = 0; i < MODULE_COUNT; i++) {
                    state.ModulePositions[i] = SwerveModulePosition.struct.unpack(bb);
                }

                state.RawHeading = Rotation2d.struct.unpack(bb);
                state.Timestamp = bb.getDouble();
                state.OdometryPeriod = bb.getDouble();
                state.SuccessfulDaqs = bb.getInt();
                state.FailedDaqs = bb.getInt();

                return state;
            }

            @Override
            public void pack(final ByteBuffer bb, final SwerveDriveState state) {
                Pose2d.struct.pack(bb, state.getPose());
                ChassisVelocities.struct.pack(bb, state.Velocity);

                for (int i = 0; i < MODULE_COUNT; i++) {
                    SwerveModuleVelocity.struct.pack(bb, state.ModuleVelocities[i]);
                }

                for (int i = 0; i < MODULE_COUNT; i++) {
                    SwerveModuleVelocity.struct.pack(bb, state.ModuleTargets[i]);
                }

                for (int i = 0; i < MODULE_COUNT; i++) {
                    SwerveModulePosition.struct.pack(bb, state.ModulePositions[i]);
                }

                Rotation2d.struct.pack(bb, state.RawHeading);
                bb.putDouble(state.Timestamp);
                bb.putDouble(state.OdometryPeriod);
                bb.putInt(state.SuccessfulDaqs);
                bb.putInt(state.FailedDaqs);
            }
        }
    }

    void updateInputs(final SwerveIOInputs inputs, final ModuleIOInputs[] moduleIOInputs);

    void setControl(final SwerveRequest request);

    void resetPose(final Pose2d pose);

    void addVisionMeasurement(
            final Pose2d visionRobotPose,
            final double ctreTimestamp_s,
            final Matrix<N3, N1> visionMeasurementStdDevs);

    void setOperatorForwardDirectionCustom(final Rotation2d forwardDirection);
}
