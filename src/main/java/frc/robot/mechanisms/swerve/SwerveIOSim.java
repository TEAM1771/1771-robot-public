package frc.robot.mechanisms.swerve;

import frc.lib.sim.SimLoop;
import frc.robot.constants.Constants;
import org.wpilib.system.RobotController;

class SwerveIOSim extends SwerveIOReal {
    SwerveIOSim() {
        SimLoop.start(
                "Swerve",
                Constants.SIM_UPDATE_PERIOD__s,
                dt_s -> drivetrain.updateSimState(dt_s, RobotController.getBatteryVoltage()));
    }
}
