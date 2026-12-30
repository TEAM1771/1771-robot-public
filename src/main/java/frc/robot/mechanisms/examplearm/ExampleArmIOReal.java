package frc.robot.mechanisms.examplearm;

import static frc.robot.mechanisms.examplearm.ExampleArmConstants.Inner.*;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.lib.io.SignalRates;
import frc.lib.io.motor.MotorSignals;
import frc.lib.utils.Phoenix6Utils;

class ExampleArmIOReal implements ExampleArmIO {
    protected final TalonFX motor = new TalonFX(MOTOR_ID, CAN_BUS);

    private final MotorSignals signals = new MotorSignals(motor);
    private final StatusSignal<Double> closedLoopReference =
            signals.add(SignalRates.DEFAULT.fast_Hz(), motor.getClosedLoopReference(false));

    private final PositionVoltage positionVoltage = new PositionVoltage(0);
    private final VoltageOut voltageOutIgnoringSoftLimits =
            new VoltageOut(0).withIgnoreSoftwareLimits(true);

    ExampleArmIOReal() {
        Phoenix6Utils.tryUntilOk(motor, () -> motor.getConfigurator().apply(CONFIG));
    }

    @Override
    public void updateInputs(final ExampleArmIOInputs inputs) {
        inputs.motor = signals.read();
        inputs.closedLoopReference_tr = closedLoopReference.getValueAsDouble();
    }

    @Override
    public void controlPositionVoltage(final double position_tr) {
        motor.setControl(positionVoltage.withPosition(position_tr));
    }

    @Override
    public void controlVoltageOutIgnoringSoftLimits(final double voltage_V) {
        motor.setControl(voltageOutIgnoringSoftLimits.withOutput(voltage_V));
    }

    @Override
    public void setPosition(final double position_tr) {
        Phoenix6Utils.tryUntilOk(motor, () -> motor.setPosition(position_tr));
    }
}
