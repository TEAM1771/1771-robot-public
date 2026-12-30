package frc.robot.mechanisms.swerve;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.lib.geometry.GeometryUtils;
import org.wpilib.command3.Command;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Rotation2d;

public class SwerveSysId {
    private final SysIdRoutine linearVoltageRoutine;
    private final SysIdRoutine linearTorqueCurrentRoutine;
    private final SysIdRoutine angularVoltageRoutine;

    public SwerveSysId(final Swerve swerve) {
        final SwerveRequest.SysIdSwerveTranslation translationVoltage =
                new SwerveRequest.SysIdSwerveTranslation();
        final RequestSysIdSwerveTranslationTorqueCurrent translationTorqueCurrent =
                new RequestSysIdSwerveTranslationTorqueCurrent();
        final RequestSysIdSwerveRotationVoltage rotationVoltage =
                new RequestSysIdSwerveRotationVoltage();

        linearVoltageRoutine =
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                Volts.of(2).per(Second),
                                Volts.of(6),
                                Seconds.of(12),
                                state ->
                                        SignalLogger.writeString(
                                                "SysIdLinearVoltage_State", state.toString())),
                        new SysIdRoutine.SysIdMechanism(
                                voltage ->
                                        applyInNone(
                                                swerve, translationVoltage.withVoltage(voltage)),
                                null,
                                swerve));

        linearTorqueCurrentRoutine =
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                // Actually amps per second, not volts per second
                                Volts.of(4).per(Second),
                                // Actually amps, not volts
                                Volts.of(12),
                                Seconds.of(20),
                                state ->
                                        SignalLogger.writeString(
                                                "SysIdLinearTorqueCurrent_State",
                                                state.toString())),
                        new SysIdRoutine.SysIdMechanism(
                                // SysIdRoutine only works in volts, so the number of volts is used
                                // as amps
                                voltage ->
                                        applyInNone(
                                                swerve,
                                                translationTorqueCurrent.withTorqueCurrent(
                                                        voltage.in(Volts))),
                                null,
                                swerve));

        angularVoltageRoutine =
                new SysIdRoutine(
                        new SysIdRoutine.Config(
                                Volts.of(1).per(Second),
                                Volts.of(10),
                                Seconds.of(20),
                                state ->
                                        SignalLogger.writeString(
                                                "SysIdAngularVoltage_State", state.toString())),
                        new SysIdRoutine.SysIdMechanism(
                                voltage ->
                                        applyInNone(
                                                swerve,
                                                rotationVoltage.withVoltage(voltage.in(Volts))),
                                null,
                                swerve));
    }

    public Command linearVoltageQuasistaticCmd(final SysIdRoutine.Direction direction) {
        return linearVoltageRoutine.quasistatic(direction);
    }

    public Command linearVoltageDynamicCmd(final SysIdRoutine.Direction direction) {
        return linearVoltageRoutine.dynamic(direction);
    }

    public Command linearTorqueCurrentQuasistaticCmd(final SysIdRoutine.Direction direction) {
        return linearTorqueCurrentRoutine.quasistatic(direction);
    }

    public Command linearTorqueCurrentDynamicCmd(final SysIdRoutine.Direction direction) {
        return linearTorqueCurrentRoutine.dynamic(direction);
    }

    public Command angularVoltageQuasistaticCmd(final SysIdRoutine.Direction direction) {
        return angularVoltageRoutine.quasistatic(direction);
    }

    public Command angularVoltageDynamicCmd(final SysIdRoutine.Direction direction) {
        return angularVoltageRoutine.dynamic(direction);
    }

    private static void applyInNone(final Swerve swerve, final SwerveRequest request) {
        swerve.setDesiredState(SwerveState.None.INSTANCE);
        swerve.applyRequest(request);
    }

    private static class RequestSysIdSwerveTranslationTorqueCurrent implements SwerveRequest {
        private double torqueCurrent_A = 0;

        private final TorqueCurrentFOC driveRequest = new TorqueCurrentFOC(0);
        private final PositionVoltage steerRequestVoltage = new PositionVoltage(0);
        private final PositionTorqueCurrentFOC steerRequestTorqueCurrent =
                new PositionTorqueCurrentFOC(0);

        @Override
        public StatusCode apply(
                final SwerveDrivetrain.SwerveControlParameters parameters,
                final SwerveModule<?, ?, ?>... modulesToApply) {
            for (final SwerveModule<?, ?, ?> swerveModule : modulesToApply) {
                switch (swerveModule.getSteerClosedLoopOutputType()) {
                    case Voltage ->
                            swerveModule.apply(
                                    driveRequest.withOutput(torqueCurrent_A),
                                    steerRequestVoltage.withPosition(0));
                    case TorqueCurrentFOC ->
                            swerveModule.apply(
                                    driveRequest.withOutput(torqueCurrent_A),
                                    steerRequestTorqueCurrent.withPosition(0));
                }
            }
            return StatusCode.OK;
        }

        RequestSysIdSwerveTranslationTorqueCurrent withTorqueCurrent(final double torqueCurrent_A) {
            this.torqueCurrent_A = torqueCurrent_A;
            return this;
        }
    }

    private static class RequestSysIdSwerveRotationVoltage implements SwerveRequest {
        private double voltage_V = 0;

        private final VoltageOut driveRequest = new VoltageOut(0);
        private final PositionVoltage steerRequestVoltage = new PositionVoltage(0);
        private final PositionTorqueCurrentFOC steerRequestTorqueCurrent =
                new PositionTorqueCurrentFOC(0);

        @Override
        public StatusCode apply(
                final SwerveDrivetrain.SwerveControlParameters parameters,
                final SwerveModule<?, ?, ?>... modulesToApply) {
            for (int i = 0; i < modulesToApply.length; i++) {
                final Rotation2d angle =
                        GeometryUtils.getAngle(parameters.moduleLocations[i])
                                .plus(Rotation2d.CCW_90DEG);
                final SwerveModule<?, ?, ?> swerveModule = modulesToApply[i];

                switch (swerveModule.getSteerClosedLoopOutputType()) {
                    case Voltage ->
                            swerveModule.apply(
                                    driveRequest.withOutput(voltage_V),
                                    steerRequestVoltage.withPosition(angle.getRotations()));
                    case TorqueCurrentFOC ->
                            swerveModule.apply(
                                    driveRequest.withOutput(voltage_V),
                                    steerRequestTorqueCurrent.withPosition(angle.getRotations()));
                }
            }
            return StatusCode.OK;
        }

        RequestSysIdSwerveRotationVoltage withVoltage(final double voltage_V) {
            this.voltage_V = voltage_V;
            return this;
        }
    }
}
