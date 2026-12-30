package frc.robot.mechanisms.examplearm;

import frc.lib.io.motor.MotorInputs;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;

@GenerateBlank
interface ExampleArmIO {
    @AutoLog
    class ExampleArmIOInputs {
        public MotorInputs motor = MotorInputs.EMPTY;

        /**
         * Mechanism-specific extra: the position the Talon's closed loop is driving to right now.
         * Extras like this go next to the records as plain fields; see {@link ExampleArmIOReal} for
         * how the signal is added.
         */
        public double closedLoopReference_tr = 0;
    }

    void updateInputs(final ExampleArmIOInputs inputs);

    void controlPositionVoltage(final double position_tr);

    /**
     * Drives at {@code voltage_V}, ignoring soft limits, e.g. while zeroing before they are valid.
     */
    void controlVoltageOutIgnoringSoftLimits(final double voltage_V);

    void setPosition(final double position_tr);
}
