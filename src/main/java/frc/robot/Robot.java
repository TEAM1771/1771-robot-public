// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import frc.lib.closeable.ToClose;
import frc.lib.commands.CommandLogger;
import frc.lib.control.DeltaTime;
import frc.lib.loop.IOMechanism;
import frc.lib.loop.IOService;
import frc.lib.mode.RobotMode;
import frc.lib.utils.BatteryStatusAlert;
import frc.lib.utils.StatusSignals;
import frc.robot.constants.BuildConstants;
import frc.robot.constants.Constants;
import frc.robot.mechanisms.examplearm.ExampleArm;
import frc.robot.mechanisms.swerve.Swerve;
import frc.robot.mechanisms.swerve.SwerveState;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.ThreadLocalRandom;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.XboxController;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.math.util.MathShared;
import org.wpilib.math.util.MathSharedStore;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.Units;

public final class Robot extends LoggedRobot {
    private final Scheduler scheduler = Scheduler.getDefault();
    private final Field2d field2d = new Field2d();
    private final CommandXboxController driverController =
            new CommandXboxController(Constants.ControllerPorts.DRIVER);
    private final CommandXboxController operatorController =
            new CommandXboxController(Constants.ControllerPorts.OPERATOR);

    private final Swerve swerve = new Swerve(Constants.ROBOT_MODE);

    // Forward on the left stick is +x, away from the driver, so Y feeds x and X feeds y;
    // TeleopDrive flips the signs
    // noinspection SuspiciousNameCombination
    private final SwerveState.TeleopDrive teleopDrive =
            new SwerveState.TeleopDrive(
                    driverController::getLeftY,
                    driverController::getLeftX,
                    driverController::getRightX);

    private final ExampleArm exampleArm = new ExampleArm(Constants.ROBOT_MODE);

    private final Commands commands = new Commands(exampleArm);

    public Robot() {
        // Before super(), so a wrong mode fails before any field creates hardware
        checkRobotMode();
        super(Constants.LOOP_PERIOD__s);
        DeltaTime.setDefaultPeriod(Constants.LOOP_PERIOD__s);
        setLoopOverrunWarningTimeout(Constants.LOOP_OVERRUN_WARNING_TIMEOUT__s);
        silenceRotation2dWarnings();
        recordGitMetadata();
        initializeLogger();

        ToClose.hook();

        RobotController.setBrownoutVoltages(
                Constants.BROWNOUT_VOLTAGE__V, Constants.RECOVERY_VOLTAGE__V);
        BatteryStatusAlert.initialize(Constants.ROBOT_MODE, Constants.PLAY_LOW_BATTERY_SONG);

        disableDriverDeadbands();
        configureBindings();
    }

    @Override
    public void robotPeriodic() {
        // First, so the warning stops on enable before any mechanism sends its outputs; motors
        // playing in the Orchestra ignore every other control request
        BatteryStatusAlert.periodic();

        StatusSignals.refreshAll();

        IOMechanism.runUpdateInputs();
        scheduler.run();
        CommandLogger.periodic();

        IOService.runAll();
        IOMechanism.runProcessOutputs();

        field2d.setRobotPose(swerve.getPose());
        Telemetry.log("Field", field2d);
    }

    @Override
    public void autonomousStart() {
        swerve.setDesiredState(SwerveState.Preset.IDLE);
    }

    @Override
    public void disabledStart() {}

    @Override
    public void teleopStart() {
        swerve.setDesiredState(teleopDrive);
    }

    @Override
    public void utilityStart() {
        scheduler.cancelAll();
        swerve.setDesiredState(SwerveState.Preset.IDLE);
    }

    /** Turns off WPILib's default stick deadbands, since TeleopDrive applies its own. */
    private void disableDriverDeadbands() {
        final XboxController controller = driverController.getController();
        controller.setLeftXDeadband(0);
        controller.setLeftYDeadband(0);
        controller.setRightXDeadband(0);
    }

    private void configureBindings() {}

    /** Fails startup if {@code ROBOT_MODE} doesn't match where the code is running. */
    private static void checkRobotMode() {
        if ((RobotBase.isReal() && Constants.ROBOT_MODE == RobotMode.SIM)
                || (RobotBase.isSimulation() && Constants.ROBOT_MODE == RobotMode.REAL)) {
            throw new IllegalStateException(
                    String.format(
                            "ROBOT_MODE is %s, but the code is running on %s",
                            Constants.ROBOT_MODE, RobotBase.getRuntimeType()));
        }
    }

    /** Suppresses WPILib's warning for a zero-valued {@code Rotation2d}. */
    private void silenceRotation2dWarnings() {
        final MathShared mathShared = MathSharedStore.getMathShared();
        MathSharedStore.setMathShared(
                new MathShared() {
                    @Override
                    public void reportError(
                            final String error, final StackTraceElement[] stackTrace) {
                        if (error.startsWith("x and y components of Rotation2d are zero")) {
                            return;
                        }
                        mathShared.reportError(error, stackTrace);
                    }

                    @Override
                    public double getTimestamp() {
                        return mathShared.getTimestamp();
                    }
                });
    }

    /** Records project and source-control details in the AdvantageKit log. */
    private void recordGitMetadata() {
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);

        // BuildConstants is regenerated on every build, so its value isn't actually constant
        // noinspection ConstantValue
        switch (BuildConstants.DIRTY) {
            case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
            case 1 -> Logger.recordMetadata("GitDirty", "Uncommitted changes");
            default -> Logger.recordMetadata("GitDirty", "Unknown");
        }
    }

    /** Configures AdvantageKit and Phoenix logging for the current robot mode, then starts both. */
    private void initializeLogger() {
        // Only REAL has an id, which matches its Phoenix log to its AdvantageKit log
        String logId = null;

        switch (Constants.ROBOT_MODE) {
            case REAL -> {
                Logger.addDataReceiver(new WPILOGWriter(Constants.LOG_PATH));
                Logger.addDataReceiver(new NT4Publisher());

                // Embeds the Phoenix log in the AdvantageKit log
                Logger.setVendorLogDirectory(Constants.VENDOR_LOG_PATH);

                logId = Long.toUnsignedString(ThreadLocalRandom.current().nextLong(), 36);
                Logger.recordMetadata("LogId", logId);
            }
            case SIM -> {
                final String simLogPath = "logs";
                try {
                    Files.createDirectories(Path.of(simLogPath));
                } catch (final IOException ioException) {
                    DriverStationErrors.reportError(
                            String.format(
                                    "Failed to create sim log path \"%s\".\n%s",
                                    simLogPath, ioException),
                            false);
                }

                SignalLogger.setPath(simLogPath);
                Logger.addDataReceiver(new WPILOGWriter(simLogPath));
                Logger.addDataReceiver(new NT4Publisher());

                DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
                DriverStationSim.notifyNewData();

                // Like the field, disable the robot once the autonomous period is over
                final Command simAutonomousTimeout =
                        Command.noRequirements(
                                        coroutine -> {
                                            coroutine.wait(Units.Seconds.of(20));

                                            DriverStationSim.setEnabled(false);
                                            DriverStationSim.notifyNewData();
                                        })
                                .named("SimAutonomousTimeout");
                RobotModeTriggers.autonomous().whileTrue(simAutonomousTimeout);
            }
            case REPLAY -> {
                setUseTiming(false);

                final String replayLogPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(replayLogPath));
                Logger.addDataReceiver(
                        new WPILOGWriter(LogFileUtil.addPathSuffix(replayLogPath, "_sim"))
                                .withNoCompression());
            }
            case DISABLED -> {}
        }

        CommandLogger.initialize(scheduler);

        Logger.start();

        // Vendor log capture skips files from before Logger.start(), so Phoenix starts after it
        if (Constants.ROBOT_MODE == RobotMode.REAL) {
            SignalLogger.setPath(Constants.VENDOR_LOG_PATH);
        }
        SignalLogger.enableAutoLogging(true);
        SignalLogger.start();
        // Written after start() so the Phoenix log is running to receive it
        if (logId != null) {
            SignalLogger.writeString("LogId", logId);
        }
        ToClose.add(SignalLogger::stop);
    }
}
