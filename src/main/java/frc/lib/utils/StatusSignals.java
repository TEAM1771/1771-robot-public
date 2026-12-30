package frc.lib.utils;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignalCollection;
import java.util.HashMap;
import java.util.Map;

/**
 * Groups Phoenix status signals by CAN bus so they can all be refreshed together once per loop.
 *
 * <p>Registered signals only update when {@link #refreshAll()} is called.
 */
public final class StatusSignals {
    private static final Map<String, StatusSignalCollection> collectionsByBus = new HashMap<>();

    private StatusSignals() {}

    /** Adds signals to the refresh group for their CAN bus. */
    public static void register(final CANBus canBus, final BaseStatusSignal... statusSignals) {
        collectionsByBus
                .computeIfAbsent(canBus.getName(), _ -> new StatusSignalCollection())
                .addSignals(statusSignals);
    }

    /** Refreshes every registered signal, one batched call per CAN bus. */
    public static void refreshAll() {
        for (final StatusSignalCollection collection : collectionsByBus.values()) {
            collection.refreshAll();
        }
    }
}
