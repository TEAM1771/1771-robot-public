package frc.robot.mechanisms.swerve;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.DriveMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerMotorArrangement;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import frc.robot.constants.Constants;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;

public final class SwerveConstants {
    private SwerveConstants() {}

    public static final double MAX_LINEAR_SPEED__mps = 0;

    interface Inner {
        // Logging
        String LOG_KEY = "Mechanisms/Swerve";
        String ODOMETRY_LOG_KEY = LOG_KEY + "/Odometry";

        // Geometry
        double WHEEL_BASE__m = 0;
        double TRACK_WIDTH__m = 0;

        // Current limits
        double SLIP_CURRENT__A = 0;

        // Directions
        boolean DRIVE_MOTOR_INVERTED = false;
        boolean STEER_MOTOR_INVERTED = false;
        boolean ENCODER_INVERTED = false;

        // Odometry and pose estimation
        double ODOMETRY_FREQUENCY__Hz = 250;
        double ODOMETRY_BUFFER_HISTORY__s = 1.5;
        int ODOMETRY_BUFFER_SIZE = requireHoldsOneLoop(40);
        Vector<N3> ODOMETRY_STD_DEVS__m_m_rad = VecBuilder.fill(0.1, 0.1, 0.01);
        Vector<N3> VISION_STD_DEVS__m_m_rad = VecBuilder.fill(2, 2, 1);
        boolean REPLAY_REESTIMATES_POSE = false;

        // Phoenix drivetrain and module constants
        SwerveDrivetrainConstants<Pigeon2Configuration> DRIVETRAIN_CONSTANTS =
                new SwerveDrivetrainConstants<Pigeon2Configuration>()
                        .withNetwork(Constants.CANBus.RAPTOR.canBus)
                        .withPigeonType(SwerveDrivetrainConstants.PigeonArrangement.Pigeon2)
                        .withPigeonId(0)
                        .withPigeonConfigs(
                                new Pigeon2Configuration()
                                        .withMountPose(
                                                new MountPoseConfigs()
                                                        .withMountPoseRoll(0)
                                                        .withMountPosePitch(0)
                                                        .withMountPoseYaw(0)));

        String[] MODULE_NAMES = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};

        SwerveModuleConstants<?, ?, ?>[] MODULE_CONSTANTS = createModuleConstants();

        int MODULE_COUNT = requireOneNamePerModule(MODULE_CONSTANTS.length);

        private static int requireHoldsOneLoop(final int bufferSize) {
            final int minBufferSize =
                    (int) Math.ceil(Constants.LOOP_PERIOD__s * ODOMETRY_FREQUENCY__Hz);
            if (bufferSize < minBufferSize) {
                throw new IllegalStateException(
                        String.format(
                                "ODOMETRY_BUFFER_SIZE is %d but must be at least %d to hold one loop of odometry samples",
                                bufferSize, minBufferSize));
            }
            return bufferSize;
        }

        private static int requireOneNamePerModule(final int moduleCount) {
            if (MODULE_NAMES.length != moduleCount) {
                throw new IllegalStateException(
                        String.format(
                                "There are %d MODULE_CONSTANTS but %d MODULE_NAMES",
                                moduleCount, MODULE_NAMES.length));
            }
            return moduleCount;
        }

        private static SwerveModuleConstants<?, ?, ?>[] createModuleConstants() {
            final var factory =
                    new SwerveModuleConstantsFactory<
                                    TalonFXConfiguration,
                                    TalonFXConfiguration,
                                    CANcoderConfiguration>()
                            .withDriveMotorGearRatio(0)
                            .withSteerMotorGearRatio(0)
                            .withCouplingGearRatio(0)
                            .withWheelRadius(0)
                            .withDriveMotorGains(new Slot0Configs().withKS(0).withKV(0).withKP(0))
                            .withSteerMotorGains(
                                    new Slot0Configs()
                                            .withKS(0)
                                            .withKV(0)
                                            .withKP(0)
                                            .withKD(0)
                                            .withStaticFeedforwardSign(
                                                    StaticFeedforwardSignValue.UseClosedLoopSign))
                            .withDriveMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
                            .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
                            .withSlipCurrent(SLIP_CURRENT__A)
                            .withSpeedAt12Volts(MAX_LINEAR_SPEED__mps)
                            .withDriveMotorType(DriveMotorArrangement.TalonFX_Integrated_KrakenX60)
                            .withSteerMotorType(SteerMotorArrangement.TalonFX_Integrated_KrakenX44)
                            .withFeedbackSource(SteerFeedbackType.FusedCANcoder)
                            .withDriveMotorInitialConfigs(
                                    new TalonFXConfiguration()
                                            .withCurrentLimits(
                                                    new CurrentLimitsConfigs()
                                                            .withSupplyCurrentLimit(0)
                                                            .withSupplyCurrentLimitEnable(true))
                                            .withOpenLoopRamps(
                                                    new OpenLoopRampsConfigs()
                                                            .withVoltageOpenLoopRampPeriod(0))
                                            .withClosedLoopRamps(
                                                    new ClosedLoopRampsConfigs()
                                                            .withVoltageClosedLoopRampPeriod(0)))
                            .withSteerMotorInitialConfigs(
                                    new TalonFXConfiguration()
                                            .withCurrentLimits(
                                                    new CurrentLimitsConfigs()
                                                            .withStatorCurrentLimit(0)
                                                            .withStatorCurrentLimitEnable(true)
                                                            .withSupplyCurrentLimit(0)
                                                            .withSupplyCurrentLimitEnable(true)))
                            .withEncoderInitialConfigs(new CANcoderConfiguration())
                            .withDriveInertia(0.01) // kg_sq_m
                            .withSteerInertia(0.01) // kg_sq_m
                            .withDriveFrictionVoltage(0.2) // V
                            .withSteerFrictionVoltage(0.2); // V

            // Steer motor ID, drive motor ID, CANcoder ID, CANcoder magnet offset (tr), then
            // location
            return new SwerveModuleConstants<?, ?, ?>[] {
                factory.createModuleConstants(
                        0,
                        0,
                        0,
                        0,
                        WHEEL_BASE__m / 2,
                        TRACK_WIDTH__m / 2,
                        DRIVE_MOTOR_INVERTED,
                        STEER_MOTOR_INVERTED,
                        ENCODER_INVERTED),
                factory.createModuleConstants(
                        0,
                        0,
                        0,
                        0,
                        WHEEL_BASE__m / 2,
                        -TRACK_WIDTH__m / 2,
                        DRIVE_MOTOR_INVERTED,
                        STEER_MOTOR_INVERTED,
                        ENCODER_INVERTED),
                factory.createModuleConstants(
                        0,
                        0,
                        0,
                        0,
                        -WHEEL_BASE__m / 2,
                        TRACK_WIDTH__m / 2,
                        DRIVE_MOTOR_INVERTED,
                        STEER_MOTOR_INVERTED,
                        ENCODER_INVERTED),
                factory.createModuleConstants(
                        0,
                        0,
                        0,
                        0,
                        -WHEEL_BASE__m / 2,
                        -TRACK_WIDTH__m / 2,
                        DRIVE_MOTOR_INVERTED,
                        STEER_MOTOR_INVERTED,
                        ENCODER_INVERTED)
            };
        }

        // Driving behavior
        interface Teleop {
            double MAX_LINEAR_SPEED__mps = SwerveConstants.MAX_LINEAR_SPEED__mps;
            double MAX_ANGULAR_SPEED__tps = 1.0;

            double TRANSLATION_DEADBAND = 0.15;
            double ROTATION_DEADBAND = 0.15;
            double INPUT_EXPONENT = 1.7;

            interface Capped {
                double MAX_LINEAR_SPEED__mps = Teleop.MAX_LINEAR_SPEED__mps * 0.25;
                double MAX_ANGULAR_SPEED__tps = Teleop.MAX_ANGULAR_SPEED__tps;
                double MAX_LINEAR_ACCELERATION__mps_sq = UnitConversions.feetToMeters(30);
                double MAX_LINEAR_DECELERATION__mps_sq = UnitConversions.feetToMeters(100);
                double MAX_ANGULAR_ACCELERATION__tps_sq = Teleop.MAX_ANGULAR_SPEED__tps / 0.3;
            }
        }
    }
}
