package frc.lib.sim.motors;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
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
 * {@link SimMotorController} for one or more {@link TalonFX}s driving the same mechanism through a
 * physics model.
 *
 * <p>Typical usage from an IOSim:
 *
 * <pre>{@code
 * new TalonFXSim(GEAR_RATIO, armSim, motor)
 *         .withMotorType(TalonFXSimState.MotorType.KrakenX44)
 *         .withOrientation(ChassisReference.Clockwise_Positive)
 *         .withFrictionVoltage(0.25)
 *         .start(Constants.SIM_UPDATE_PERIOD__s);
 * }</pre>
 *
 * <p>Any model can be used through the callback constructor: {@code setModelInputVoltage} takes the
 * applied voltage, {@code updateModel} steps it by a time in seconds, and the two suppliers read
 * back the mechanism angle and angular velocity in radians.
 */
public class TalonFXSim implements SimMotorController {
    private final List<TalonFX> talonFXControllers;
    private final List<TalonFXSimState> simStates;
    private final DoubleConsumer updateModel;
    private final DoubleConsumer setModelInputVoltage;
    private final DoubleSupplier angularPosition_rad;
    private final DoubleSupplier angularVelocity_rad_per_s;
    private final double gearRatio;

    /** Controller whose output voltage and current represent the whole group. */
    private final TalonFXSimState primarySimState;

    private double frictionVoltage_V = 0;

    private boolean hasRemoteSensor = false;
    private SimFeedbackSensor feedbackSensor;

    /**
     * Drives {@link TalonFX}s from a physics model given as callbacks.
     *
     * @param gearRatio motor rotations per mechanism rotation
     * @param updateModel steps the physics model by the given time in seconds
     * @param setModelInputVoltage sets the physics model's input voltage
     * @param angularPosition_rad reads the mechanism angle from the physics model
     * @param angularVelocity_rad_per_s reads the mechanism angular velocity from the physics model
     * @param talonFX the controller whose output drives the model
     * @param moreControllers other controllers on the same mechanism; they get the same rotor state
     */
    public TalonFXSim(
            final double gearRatio,
            final DoubleConsumer updateModel,
            final DoubleConsumer setModelInputVoltage,
            final DoubleSupplier angularPosition_rad,
            final DoubleSupplier angularVelocity_rad_per_s,
            final TalonFX talonFX,
            final TalonFX... moreControllers) {
        this.talonFXControllers = toList(talonFX, moreControllers);
        this.simStates = getSimStatesFromControllers(talonFXControllers);
        this.updateModel = updateModel;
        this.setModelInputVoltage = setModelInputVoltage;
        this.angularPosition_rad = angularPosition_rad;
        this.angularVelocity_rad_per_s = angularVelocity_rad_per_s;
        this.gearRatio = gearRatio;

        this.primarySimState = simStates.getFirst();
    }

    /**
     * Drives {@link TalonFX}s from a {@link DCMotorSim} (rollers, flywheels, etc.).
     *
     * @param gearRatio motor rotations per mechanism rotation
     * @param sim the physics model
     * @param talonFX the controller whose output drives the model
     * @param moreControllers other controllers on the same mechanism; they get the same rotor state
     */
    public TalonFXSim(
            final double gearRatio,
            final DCMotorSim sim,
            final TalonFX talonFX,
            final TalonFX... moreControllers) {
        this(
                gearRatio,
                sim::update,
                sim::setInputVoltage,
                sim::getAngularPosition,
                sim::getAngularVelocity,
                talonFX,
                moreControllers);
    }

    /**
     * Drives {@link TalonFX}s from a {@link SingleJointedArmSim}.
     *
     * @param gearRatio motor rotations per mechanism rotation
     * @param sim the physics model
     * @param talonFX the controller whose output drives the model
     * @param moreControllers other controllers on the same mechanism; they get the same rotor state
     */
    public TalonFXSim(
            final double gearRatio,
            final SingleJointedArmSim sim,
            final TalonFX talonFX,
            final TalonFX... moreControllers) {
        this(
                gearRatio,
                sim::update,
                sim::setInputVoltage,
                sim::getAngle,
                sim::getVelocity,
                talonFX,
                moreControllers);
    }

    private static List<TalonFX> toList(final TalonFX talonFX, final TalonFX... moreControllers) {
        final List<TalonFX> controllers = new ArrayList<>(moreControllers.length + 1);
        controllers.add(talonFX);
        controllers.addAll(Arrays.asList(moreControllers));
        return List.copyOf(controllers);
    }

    private static List<TalonFXSimState> getSimStatesFromControllers(
            final List<TalonFX> talonFXControllers) {
        final List<TalonFXSimState> simStates = new ArrayList<>(talonFXControllers.size());
        for (final TalonFX talonFX : talonFXControllers) {
            simStates.add(talonFX.getSimState());
        }
        return simStates;
    }

    /**
     * Sets the simulated motor type on every controller.
     *
     * @param motorType the motor type
     * @return this
     */
    public TalonFXSim withMotorType(final TalonFXSimState.MotorType motorType) {
        for (final TalonFXSimState simState : simStates) {
            simState.setMotorType(motorType);
        }
        return this;
    }

    /**
     * Sets the chassis orientation of every controller: the sign relationship between the physics
     * model and the motor, which matters where direction is physically meaningful (e.g. gravity on
     * an arm).
     *
     * @param orientation the orientation
     * @return this
     */
    public TalonFXSim withOrientation(final ChassisReference orientation) {
        for (final TalonFXSimState simState : simStates) {
            simState.Orientation = orientation;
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
    public TalonFXSim withFrictionVoltage(final double frictionVoltage_V) {
        this.frictionVoltage_V = frictionVoltage_V;
        return this;
    }

    /**
     * Builder form of {@link #attachFeedbackSensor(SimFeedbackSensor)}.
     *
     * @param feedbackSensor the sensor that should follow the mechanism
     * @return this
     */
    public TalonFXSim withFeedbackSensor(final SimFeedbackSensor feedbackSensor) {
        attachFeedbackSensor(feedbackSensor);
        return this;
    }

    /**
     * Starts updating this sim on its own notifier. Configure everything (motor type, orientation,
     * sensor, ...) before calling this.
     *
     * @param period_s update period, in seconds
     * @return this
     * @see SimLoop#start(String, double, DoubleConsumer)
     */
    public TalonFXSim start(final double period_s) {
        final StringJoiner deviceIds = new StringJoiner(", ");
        for (final TalonFX talonFX : talonFXControllers) {
            deviceIds.add(Integer.toString(talonFX.getDeviceID()));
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
        for (final TalonFXSimState simState : simStates) {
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
        for (final TalonFXSimState simState : simStates) {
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
