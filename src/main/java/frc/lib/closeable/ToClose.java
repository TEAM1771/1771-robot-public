package frc.lib.closeable;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.driverstation.DriverStationErrors;

/** Closes registered resources when the JVM shuts down. */
public final class ToClose {
    private static boolean hasClosed = false;
    private static boolean hasHooked = false;

    private static final List<AutoCloseable> toClose = new ArrayList<>();
    private static final Thread closingThread =
            new Thread(() -> {
                if (hasClosed) {
                    return;
                }
                hasClosed = true;

                for (final AutoCloseable autoCloseable : toClose) {
                    try {
                        autoCloseable.close();
                    } catch (final Exception exception) {
                        DriverStationErrors.reportError(
                                String.format("Failed to close resource: %s", exception),
                                exception.getStackTrace());
                    }
                }
            });

    private ToClose() {}

    /** Registers a resource to close on shutdown. */
    public static void add(final AutoCloseable autoCloseable) {
        toClose.add(autoCloseable);
    }

    /** Installs the shutdown hook. Call exactly once during robot startup. */
    public static void hook() {
        if (hasHooked || hasClosed) {
            throw new IllegalStateException("hook() can only be invoked once before closing");
        }

        hasHooked = true;
        Runtime.getRuntime().addShutdownHook(closingThread);
    }

    public static boolean hasClosed() {
        return hasClosed;
    }

    public static boolean hasHooked() {
        return hasHooked;
    }
}
