package frc.lib.sim.motors;

import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSSimState;
import frc.lib.sim.SimConstants;
import frc.lib.sim.SimLoop;
import frc.lib.sim.SimUtils;
import frc.lib.sim.feedback.SimFeedbackSensor;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.StringJoiner;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * {@link SimMotorController} for one or more {@link TalonFXS}s driving the same mechanism through a
 * physics model.
 *
 * <p>Typical usage from an IOSim:
 *
 * <pre>{@code
 * new TalonFXSSim(GEAR_RATIO, armSim, motor)
 *         .withOrientation(ChassisReference.Clockwise_Positive)
 *         .withFrictionVoltage(0.25)
 *         .start(Constants.SIM_UPDATE_PERIOD__s);
 * }</pre>
 *
 * <p>Unlike a TalonFX, the motor type comes from the device's {@code MotorArrangement} config, not
 * the sim state.
 *
 * <p>Any model can be used through the callback constructor: {@code setModelInputVoltage} takes the
 * applied voltage, {@code updateModel} steps it by a time in seconds, and the two suppliers read
 * back the mechanism angle and angular velocity in radians.
 */
public class TalonFXSSim implements SimMotorController {
    private final List<TalonFXS> talonFXSControllers;
    private final List<TalonFXSSimState> simStates;
    private final DoubleConsumer updateModel;
    private final DoubleConsumer setModelInputVoltage;
    private final DoubleSupplier angularPosition_rad;
    private final DoubleSupplier angularVelocity_rad_per_s;
    private final double gearRatio;

    /** Controller whose output voltage and current represent the whole group. */
    private final TalonFXSSimState primarySimState;

    private double frictionVoltage_V = 0;

    private boolean hasRemoteSensor = false;
    private SimFeedbackSensor feedbackSensor;

    /**
     * Drives {@link TalonFXS}s from a physics model given as callbacks.
     *
     * @param gearRatio motor rotations per mechanism rotation
     * @param updateModel steps the physics model by the given time in seconds
     * @param setModelInputVoltage sets the physics model's input voltage
     * @param angularPosition_rad reads the mechanism angle from the physics model
     * @param angularVelocity_rad_per_s reads the mechanism angular velocity from the physics model
     * @param talonFXS the controller whose output drives the model
     * @param moreControllers other controllers on the same mechanism; they get the same rotor state
     */
    public TalonFXSSim(
            final double gearRatio,
            final DoubleConsumer updateModel,
            final DoubleConsumer setModelInputVoltage,
            final DoubleSupplier angularPosition_rad,
            final DoubleSupplier angularVelocity_rad_per_s,
            final TalonFXS talonFXS,
            final TalonFXS... moreControllers) {
        this.talonFXSControllers = toList(talonFXS, moreControllers);
        this.simStates = getSimStatesFromControllers(talonFXSControllers);
        this.updateModel = updateModel;
        this.setModelInputVoltage = setModelInputVoltage;
        this.angularPosition_rad = angularPosition_rad;
        this.angularVelocity_rad_per_s = angularVelocity_rad_per_s;
        this.gearRatio = gearRatio;

        this.primarySimState = simStates.getFirst();
    }

    /**
     * Drives {@link TalonFXS}s from a {@link DCMotorSim} (rollers, flywheels, etc.).
     *
     * @param gearRatio motor rotations per mechanism rotation
     * @param sim the physics model
     * @param talonFXS the controller whose output drives the model
     * @param moreControllers other controllers on the same mechanism; they get the same rotor state
     */
    public TalonFXSSim(
            final double gearRatio,
            final DCMotorSim sim,
            final TalonFXS talonFXS,
            final TalonFXS... moreControllers) {
        this(
                gearRatio,
                sim::update,
                sim::setInputVoltage,
                sim::getAngularPosition,
                sim::getAngularVelocity,
                talonFXS,
                moreControllers);
    }

    /**
     * Drives {@link TalonFXS}s from a {@link SingleJointedArmSim}.
     *
     * @param gearRatio motor rotations per mechanism rotation
     * @param sim the physics model
     * @param talonFXS the controller whose output drives the model
     * @param moreControllers other controllers on the same mechanism; they get the same rotor state
     */
    public TalonFXSSim(
            final double gearRatio,
            final SingleJointedArmSim sim,
            final TalonFXS talonFXS,
            final TalonFXS... moreControllers) {
        this(
                gearRatio,
                sim::update,
                sim::setInputVoltage,
                sim::getAngle,
                sim::getVelocity,
                talonFXS,
                moreControllers);
    }

    private static List<TalonFXS> toList(
            final TalonFXS talonFXS, final TalonFXS... moreControllers) {
        final List<TalonFXS> controllers = new ArrayList<>(moreControllers.length + 1);
        controllers.add(talonFXS);
        controllers.addAll(Arrays.asList(moreControllers));
        return List.copyOf(controllers);
    }

    private static List<TalonFXSSimState> getSimStatesFromControllers(
            final List<TalonFXS> talonFXSControllers) {
        final List<TalonFXSSimState> simStates = new ArrayList<>(talonFXSControllers.size());
        for (final TalonFXS talonFXS : talonFXSControllers) {
            simStates.add(talonFXS.getSimState());
        }
        return simStates;
    }

    /**
     * Sets the motor orientation of every controller: the sign relationship between the physics
     * model and the motor, which matters where direction is physically meaningful (e.g. gravity on
     * an arm).
     *
     * @param orientation the orientation
     * @return this
     */
    public TalonFXSSim withOrientation(final ChassisReference orientation) {
        for (final TalonFXSSimState simState : simStates) {
            simState.MotorOrientation = orientation;
        }
        return this;
    }

    /**
     * Applies a static-friction deadband to the motor voltage before it reaches the physics model.
     *
     * @param frictionVoltage_V voltage required to overcome friction
     * @return this
     * @see SimUtils#addMotorFriction(double, double)
     */
    public TalonFXSSim withFrictionVoltage(final double frictionVoltage_V) {
        this.frictionVoltage_V = frictionVoltage_V;
        return this;
    }

    /**
     * Builder form of {@link #attachFeedbackSensor(SimFeedbackSensor)}.
     *
     * @param feedbackSensor the sensor that should follow the mechanism
     * @return this
     */
    public TalonFXSSim withFeedbackSensor(final SimFeedbackSensor feedbackSensor) {
        attachFeedbackSensor(feedbackSensor);
        return this;
    }

    /**
     * Starts updating this sim on its own notifier. Configure everything (orientation, sensor, ...)
     * before calling this.
     *
     * @param period_s update period, in seconds
     * @return this
     * @see SimLoop#start(String, double, DoubleConsumer)
     */
    public TalonFXSSim start(final double period_s) {
        final StringJoiner deviceIds = new StringJoiner(", ");
        for (final TalonFXS talonFXS : talonFXSControllers) {
            deviceIds.add(Integer.toString(talonFXS.getDeviceID()));
        }

        SimLoop.start(deviceIds.toString(), period_s, this::update);
        return this;
    }

    @Override
    public void attachFeedbackSensor(final SimFeedbackSensor feedbackSensor) {
        if (hasRemoteSensor) {
            throw new IllegalStateException(
                    "Attempt to attach SimFeedbackSensor when one is already attached");
        }

        this.hasRemoteSensor = true;
        this.feedbackSensor = feedbackSensor;
    }

    @Override
    public void update(final double dt_s) {
        setModelInputVoltage.accept(
                SimUtils.addMotorFriction(getMotorVoltage_V(), frictionVoltage_V));
        updateModel.accept(dt_s);

        final double mechanismAngularPosition_tr = getAngularPosition_tr();
        final double mechanismAngularVelocity_tps = getAngularVelocity_tps();

        final double batteryVoltage_V = RobotController.getBatteryVoltage();
        for (final TalonFXSSimState simState : simStates) {
            simState.setRawRotorPosition(gearRatio * mechanismAngularPosition_tr);
            simState.setRotorVelocity(gearRatio * mechanismAngularVelocity_tps);
            simState.setSupplyVoltage(
                    batteryVoltage_V
                            - (simState.getSupplyCurrent() * SimConstants.WIRING_RESISTANCE__Ohm));
        }

        if (hasRemoteSensor) {
            feedbackSensor.setSupplyVoltage(batteryVoltage_V);
            feedbackSensor.setRawPosition(mechanismAngularPosition_tr);
            feedbackSensor.setVelocity(mechanismAngularVelocity_tps);
        }
    }

    @Override
    public void rawUpdate(final double mechanismPosition_tr, final double mechanismVelocity_tps) {
        for (final TalonFXSSimState simState : simStates) {
            simState.setRawRotorPosition(gearRatio * mechanismPosition_tr);
            simState.setRotorVelocity(gearRatio * mechanismVelocity_tps);
        }

        if (hasRemoteSensor) {
            feedbackSensor.setRawPosition(mechanismPosition_tr);
            feedbackSensor.setVelocity(mechanismVelocity_tps);
        }
    }

    @Override
    public double getAngularPosition_tr() {
        return UnitConversions.radiansToRotations(angularPosition_rad.getAsDouble());
    }

    @Override
    public double getAngularVelocity_tps() {
        return UnitConversions.radiansToRotations(angularVelocity_rad_per_s.getAsDouble());
    }

    @Override
    public double getMotorVoltage_V() {
        return primarySimState.getMotorVoltage();
    }

    @Override
    public double getMotorCurrent_A() {
        return primarySimState.getTorqueCurrent();
    }
}
