package frc.lib.utils;

import java.util.NoSuchElementException;
import java.util.function.Supplier;
import org.wpilib.command3.Command;

/** Mutable holder for a value that may be absent, with commands to set or clear it. */
public class Container<T> implements Supplier<T> {
    private T value;

    public Container() {}

    public Container(final T initialValue) {
        this.value = initialValue;
    }

    /**
     * The stored value.
     *
     * @throws NoSuchElementException if no value is set; check {@link #hasValue()} first
     */
    @Override
    public T get() {
        if (value == null) {
            throw new NoSuchElementException("No value present");
        }
        return value;
    }

    /** Stores {@code value}; {@code null} clears it. */
    public void set(final T value) {
        this.value = value;
    }

    public void clear() {
        this.value = null;
    }

    /** Creates a command that stores the supplier's value when it runs. */
    public Command setCmd(final Supplier<T> valueSupplier) {
        return Command.noRequirements(_ -> set(valueSupplier.get())).named("Container/Set");
    }

    /** Creates a command that stores {@code value} when it runs. */
    public Command setCmd(final T value) {
        return setCmd(() -> value);
    }

    /** Creates a command that clears the value when it runs. */
    public Command clearCmd() {
        return Command.noRequirements(_ -> clear()).named("Container/Clear");
    }

    public boolean hasValue() {
        return value != null;
    }

    public static <T> Container<T> of(final T value) {
        return new Container<>(value);
    }

    public static <T> Container<T> empty() {
        return new Container<>();
    }
}
