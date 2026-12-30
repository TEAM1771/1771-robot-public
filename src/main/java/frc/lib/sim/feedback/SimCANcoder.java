package frc.lib.sim.feedback;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.sim.CANcoderSimState;
import frc.lib.utils.Phoenix6Utils;

/** {@link SimFeedbackSensor} for a CANcoder, optionally geared relative to the mechanism. */
public class SimCANcoder implements SimFeedbackSensor {
    private final CANcoder canCoder;
    private final CANcoderSimState simState;
    private final double sensorToMechanismRatio;

    public SimCANcoder(final CANcoder canCoder) {
        this(canCoder, 1);
    }

    /**
     * @param canCoder encoder to simulate
     * @param sensorToMechanismRatio encoder rotations per mechanism rotation, the same as Phoenix's
     *     {@code SensorToMechanismRatio}; 1 if the encoder is mounted on the mechanism
     */
    public SimCANcoder(final CANcoder canCoder, final double sensorToMechanismRatio) {
        this.canCoder = canCoder;
        this.simState = canCoder.getSimState();
        this.sensorToMechanismRatio = sensorToMechanismRatio;
    }

    @Override
    public void setSupplyVoltage(final double supplyVoltage_V) {
        Phoenix6Utils.reportIfNotOk(canCoder, simState.setSupplyVoltage(supplyVoltage_V));
    }

    @Override
    public void setRawPosition(final double position_tr) {
        Phoenix6Utils.reportIfNotOk(
                canCoder, simState.setRawPosition(position_tr * sensorToMechanismRatio));
    }

    @Override
    public void addPosition(final double delta_tr) {
        Phoenix6Utils.reportIfNotOk(
                canCoder, simState.addPosition(delta_tr * sensorToMechanismRatio));
    }

    @Override
    public void setVelocity(final double velocity_tps) {
        Phoenix6Utils.reportIfNotOk(
                canCoder, simState.setVelocity(velocity_tps * sensorToMechanismRatio));
    }
}
