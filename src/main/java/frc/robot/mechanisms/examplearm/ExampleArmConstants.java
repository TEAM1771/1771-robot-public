package frc.robot.mechanisms.examplearm;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.constants.Constants;
import org.wpilib.math.util.UnitConversions;

public final class ExampleArmConstants {
    private ExampleArmConstants() {}

    public sealed interface State {
        boolean isInterruptible();
    }

    public enum Preset implements State {
        STOW(UnitConversions.degreesToRotations(-30)),
        HORIZONTAL(0),
        SCORE(UnitConversions.degreesToRotations(75));

        final double position_tr;

        Preset(final double position_tr) {
            this.position_tr = position_tr;
        }

        @Override
        public boolean isInterruptible() {
            return true;
        }
    }

    public enum Dynamic implements State {
        ZEROING(false);

        private final boolean interruptible;

        Dynamic(final boolean interruptible) {
            this.interruptible = interruptible;
        }

        @Override
        public boolean isInterruptible() {
            return interruptible;
        }
    }

    interface Inner {
        String LOG_KEY = "Mechanisms/ExampleArm";

        CANBus CAN_BUS = Constants.CANBus.CAN_S2.canBus;
        int MOTOR_ID = 20;

        double GEAR_RATIO = 50;

        double MIN_ANGLE__tr = Preset.STOW.position_tr;
        double MAX_ANGLE__tr = UnitConversions.degreesToRotations(90);

        double TOLERANCE__tr = UnitConversions.degreesToRotations(2);

        double ZEROING_VOLTAGE__V = -1.5;
        double ZEROING_STALL_CURRENT__A = 15;
        double ZEROING_STALL_VELOCITY__tps = UnitConversions.degreesToRotations(5);
        double ZEROING_STALL_TIME__s = 0.25;

        TalonFXConfiguration CONFIG =
                new TalonFXConfiguration()
                        .withMotorOutput(
                                new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake))
                        .withCurrentLimits(
                                new CurrentLimitsConfigs()
                                        .withStatorCurrentLimit(40)
                                        .withStatorCurrentLimitEnable(true))
                        .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(GEAR_RATIO))
                        .withSlot0(
                                new Slot0Configs()
                                        .withKP(40)
                                        .withKD(1)
                                        .withKG(0.2)
                                        .withGravityType(GravityTypeValue.Arm_Cosine))
                        .withSoftwareLimitSwitch(
                                new SoftwareLimitSwitchConfigs()
                                        .withReverseSoftLimitThreshold(MIN_ANGLE__tr)
                                        .withReverseSoftLimitEnable(true)
                                        .withForwardSoftLimitThreshold(MAX_ANGLE__tr)
                                        .withForwardSoftLimitEnable(true));

        interface Sim {
            double LENGTH__m = 0.5;
            double MASS__kg = 3;
            double FRICTION__V = 0.1;
        }
    }
}
