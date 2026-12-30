package frc.robot.constants;

import frc.lib.mode.RobotMode;
import org.wpilib.hardware.bus.CANPort;

public interface Constants {
    enum CANBus {
        /** Systemcore's own CAN port. */
        CAN_S2(new com.ctre.phoenix6.CANBus(CANPort.CAN_S2)),
        /** CANivore. */
        RAPTOR(new com.ctre.phoenix6.CANBus("Raptor"));

        public final com.ctre.phoenix6.CANBus canBus;

        CANBus(final com.ctre.phoenix6.CANBus canBus) {
            this.canBus = canBus;
        }
    }

    RobotMode ROBOT_MODE = RobotMode.SIM;

    double LOOP_PERIOD__s = 0.012;
    double LOOP_OVERRUN_WARNING_TIMEOUT__s = 0.2;

    double SIM_UPDATE_PERIOD__s = 0.005;

    double BROWNOUT_VOLTAGE__V = 6;
    double RECOVERY_VOLTAGE__V = 7;

    /** Whether the motors play a song when the battery is low and the robot is disabled. */
    boolean PLAY_LOW_BATTERY_SONG = true;

    String LOG_PATH = "/U/logs";
    // Internal storage; Phoenix writes here while its log is copied into the AdvantageKit log
    String VENDOR_LOG_PATH = "/home/systemcore/logs";

    interface ControllerPorts {
        int DRIVER = 0;
        int OPERATOR = 1;
    }
}
