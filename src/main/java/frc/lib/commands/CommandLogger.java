package frc.lib.commands;

import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;

/**
 * Logs running commands and mechanism ownership to AdvantageScope's Alerts view.
 *
 * <p>Running commands show as warnings, interruptions as errors, and required mechanisms as infos.
 */
public final class CommandLogger {
    private static final String LOG_KEY = "Commands";
    private static final String ALERT_TYPE = "Alerts";

    private static final Map<Command, Command> interruptedBy = new LinkedHashMap<>();
    private static Scheduler scheduler;

    private CommandLogger() {}

    /** Starts listening to scheduler events. */
    public static void initialize(final Scheduler scheduler) {
        if (CommandLogger.scheduler == scheduler) {
            return;
        }
        if (CommandLogger.scheduler != null) {
            throw new IllegalStateException(
                    "CommandLogger was initialized with a different scheduler");
        }

        CommandLogger.scheduler = scheduler;
        scheduler.addEventListener(event -> {
            if (event instanceof SchedulerEvent.Interrupted interrupted) {
                interruptedBy.put(interrupted.command(), interrupted.interrupter());
            }
        });
    }

    /** Publishes the current command and mechanism state. */
    public static void periodic() {
        if (scheduler == null) {
            throw new IllegalStateException(
                    "CommandLogger.initialize must be called before periodic");
        }

        final Collection<Command> running = scheduler.getRunningCommands();

        logRunningCommands(running);
        logRequiredMechanisms(running);

        // After logging, so interrupters that finish within one loop still show up
        interruptedBy.values().removeIf(interrupter -> !running.contains(interrupter));
    }

    private static void logRunningCommands(final Collection<Command> running) {
        final String[] warnings =
                running.stream()
                        .filter(command -> !interruptedBy.containsValue(command))
                        .map(Command::name)
                        .toArray(String[]::new);

        final List<String> errors = new ArrayList<>();
        interruptedBy.forEach((interrupted, interrupter) ->
                errors.add(
                        interrupter.name()
                                + " interrupted "
                                + interrupted.name()
                                + " ("
                                + commonRequirements(interrupter, interrupted)
                                + ")"));

        Logger.recordOutput(LOG_KEY + "/Running/.type", ALERT_TYPE);
        Logger.recordOutput(LOG_KEY + "/Running/warnings", warnings);
        Logger.recordOutput(LOG_KEY + "/Running/errors", errors.toArray(String[]::new));
    }

    private static void logRequiredMechanisms(final Collection<Command> running) {
        // Children come after their parents, so a child takes a shared mechanism
        // over from its parent
        final Map<Mechanism, Command> owners = new LinkedHashMap<>();
        for (final Command command : running) {
            for (final Mechanism mechanism : command.requirements()) {
                owners.put(mechanism, command);
            }
        }

        final String[] infos =
                owners.entrySet().stream()
                        .map(entry ->
                                entry.getKey().getName() + " (" + entry.getValue().name() + ")")
                        .toArray(String[]::new);

        Logger.recordOutput(LOG_KEY + "/Mechanisms/.type", ALERT_TYPE);
        Logger.recordOutput(LOG_KEY + "/Mechanisms/infos", infos);
    }

    private static String commonRequirements(final Command interrupter, final Command interrupted) {
        return interrupter.requirements().stream()
                .filter(interrupted.requirements()::contains)
                .map(Mechanism::getName)
                .collect(Collectors.joining(","));
    }
}
