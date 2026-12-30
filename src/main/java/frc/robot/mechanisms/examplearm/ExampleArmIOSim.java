package frc.robot.mechanisms.examplearm;

import static frc.robot.mechanisms.examplearm.ExampleArmConstants.Inner.*;

import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.lib.sim.motors.TalonFXSim;
import frc.robot.constants.Constants;
import frc.robot.mechanisms.examplearm.ExampleArmConstants.Preset;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.SingleJointedArmSim;

class ExampleArmIOSim extends ExampleArmIOReal {
    ExampleArmIOSim() {
        final SingleJointedArmSim armSim =
                new SingleJointedArmSim(
                        DCMotor.getKrakenX60Foc(1),
                        GEAR_RATIO,
                        SingleJointedArmSim.estimateMOI(Sim.LENGTH__m, Sim.MASS__kg),
                        Sim.LENGTH__m,
                        UnitConversions.rotationsToRadians(MIN_ANGLE__tr),
                        UnitConversions.rotationsToRadians(MAX_ANGLE__tr),
                        true,
                        UnitConversions.rotationsToRadians(Preset.STOW.position_tr));

        new TalonFXSim(GEAR_RATIO, armSim, motor)
                .withMotorType(TalonFXSimState.MotorType.KrakenX60)
                .withFrictionVoltage(Sim.FRICTION__V)
                .start(Constants.SIM_UPDATE_PERIOD__s);
    }
}
