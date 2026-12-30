package frc.robot.mechanisms.examplearm;

import static frc.robot.mechanisms.examplearm.ExampleArmConstants.Inner.*;

import frc.lib.loop.IOMechanism;
import frc.lib.mode.RobotMode;
import frc.robot.mechanisms.examplearm.ExampleArmConstants.Dynamic;
import frc.robot.mechanisms.examplearm.ExampleArmConstants.Preset;
import frc.robot.mechanisms.examplearm.ExampleArmConstants.State;
import java.util.Objects;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.util.MathUtil;

public class ExampleArm extends IOMechanism {
    private final ExampleArmIO io;
    private final ExampleArmIOInputsAutoLogged inputs = new ExampleArmIOInputsAutoLogged();

    private final Debouncer zeroingStallDebouncer =
            new Debouncer(ZEROING_STALL_TIME__s, DebounceType.RISING);

    private State desiredState = Preset.STOW;
    private State currentState;

    public ExampleArm(final RobotMode robotMode) {
        this.io =
                switch (robotMode) {
                    case REAL -> new ExampleArmIOReal();
                    case SIM -> new ExampleArmIOSim();
                    case REPLAY, DISABLED -> new ExampleArmIOBlank();
                };
        enterState(Dynamic.ZEROING);
    }

    @Override
    public void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs(LOG_KEY, inputs);
    }

    @Override
    public void processOutputs() {
        if (currentState != desiredState && currentState.isInterruptible()) {
            enterState(desiredState);
        }

        switch (currentState) {
            case Preset preset -> io.controlPositionVoltage(preset.position_tr);
            case Dynamic.ZEROING -> runZeroing();
        }

        Logger.recordOutput(LOG_KEY + "/CurrentState", currentState.toString());
        Logger.recordOutput(LOG_KEY + "/DesiredState", desiredState.toString());
        Logger.recordOutput(LOG_KEY + "/AtTarget", isAtTarget());
    }

    public void setDesiredState(final Preset preset) {
        desiredState = Objects.requireNonNull(preset, "preset must not be null");
    }

    public void rezero() {
        desiredState = Preset.STOW;
        enterState(Dynamic.ZEROING);
    }

    public State getDesiredState() {
        return desiredState;
    }

    public State getCurrentState() {
        return currentState;
    }

    public double getPosition_tr() {
        return inputs.motor.position_tr();
    }

    public boolean isAtTarget() {
        if (currentState != desiredState) {
            return false;
        }
        return switch (currentState) {
            case Preset preset ->
                    MathUtil.isNear(preset.position_tr, getPosition_tr(), TOLERANCE__tr);
            case Dynamic.ZEROING -> false;
        };
    }

    private void enterState(final State state) {
        currentState = state;
        switch (state) {
            case Preset _ -> {}
            case Dynamic.ZEROING -> zeroingStallDebouncer.calculate(false);
        }
    }

    private void runZeroing() {
        io.controlVoltageOutIgnoringSoftLimits(ZEROING_VOLTAGE__V);

        final boolean stalled =
                Math.abs(inputs.motor.torqueCurrent_A()) >= ZEROING_STALL_CURRENT__A
                        && Math.abs(inputs.motor.velocity_tps()) <= ZEROING_STALL_VELOCITY__tps;
        if (!zeroingStallDebouncer.calculate(stalled)) {
            return;
        }

        io.setPosition(MIN_ANGLE__tr);
        enterState(desiredState);
    }
}
