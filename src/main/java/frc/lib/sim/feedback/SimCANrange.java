package frc.lib.sim.feedback;

import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.sim.CANrangeSimState;
import frc.lib.utils.Phoenix6Utils;

/** {@link SimFeedbackSensor} for a CANrange that measures distance to a rotating mechanism. */
public class SimCANrange implements SimFeedbackSensor {
    private final CANrange canRange;
    private final CANrangeSimState simState;

    private final double distancePerRotation_m;

    /**
     * @param canRange range sensor to simulate
     * @param distancePerRotation_m measured distance per mechanism rotation
     */
    public SimCANrange(final CANrange canRange, final double distancePerRotation_m) {
        this.canRange = canRange;
        this.simState = canRange.getSimState();

        this.distancePerRotation_m = distancePerRotation_m;
    }

    @Override
    public void setSupplyVoltage(final double supplyVoltage_V) {
        Phoenix6Utils.reportIfNotOk(canRange, simState.setSupplyVoltage(supplyVoltage_V));
    }

    @Override
    public void setRawPosition(final double position_tr) {
        Phoenix6Utils.reportIfNotOk(
                canRange, simState.setDistance(position_tr * distancePerRotation_m));
    }
}
