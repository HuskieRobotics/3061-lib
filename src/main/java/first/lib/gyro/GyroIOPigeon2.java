/*
 * Initially from https://github.com/Mechanical-Advantage/SwerveDevelopment
 */

package first.lib.gyro;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import first.lib.RobotConfig;
import first.lib.phoenix6.Phoenix6Util;
import first.lib.subsystem.FaultReporter;
import first.robot.Constants;
import java.util.function.Supplier;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.util.Alert;

/**
 * A Pigeon 2, either as a gyro for the robot or to measure the orientation of a mechanism that it
 * is mounted on (e.g., a second Pigeon on an arm).
 *
 * <p>Its configuration is applied and verified when it is created, as every Phoenix device's is.
 * The mount pose in the configuration describes how the Pigeon is mounted on the robot or
 * mechanism; every angle and angular velocity that it reports is relative to that pose.
 *
 * <p>It is registered with {@link FaultReporter}, which checks it for faults, alerts if it reports
 * bad CAN communication, and optimizes its CAN bus utilization.
 *
 * <p>In simulation, it reports zero unless a source of its simulated state is set (refer to {@link
 * #setSimulatedStateSource}); for a mechanism, that is usually the mechanism's simulation.
 */
public class GyroIOPigeon2 implements GyroIO {

  private static final double SIGNAL_UPDATE_FREQUENCY_HZ = 100.0;

  /**
   * The state of a simulated Pigeon: its orientation, and its angular velocities in the projected
   * frame (refer to the constructor).
   *
   * @param yawDeg the yaw in degrees
   * @param pitchDeg the pitch in degrees, which the simulated Pigeon limits to [-90, 90]
   * @param rollDeg the roll in degrees
   * @param yawRateDegPerSec the yaw rate in degrees per second
   * @param pitchRateDegPerSec the pitch rate in degrees per second
   * @param rollRateDegPerSec the roll rate in degrees per second
   */
  public record SimulatedState(
      double yawDeg,
      double pitchDeg,
      double rollDeg,
      double yawRateDegPerSec,
      double pitchRateDegPerSec,
      double rollRateDegPerSec) {}

  private final Pigeon2 gyro;
  private final StatusSignal<Angle> yawStatusSignal;
  private final StatusSignal<Angle> pitchStatusSignal;
  private final StatusSignal<Angle> rollStatusSignal;
  private final StatusSignal<AngularVelocity> angularVelocityXStatusSignal;
  private final StatusSignal<AngularVelocity> angularVelocityYStatusSignal;
  private final StatusSignal<AngularVelocity> angularVelocityZStatusSignal;

  private final Debouncer connectedDebouncer = new Debouncer(0.5);

  private final Pigeon2SimState gyroSim;
  private Supplier<SimulatedState> simulatedStateSource = null;

  /**
   * Creates a Pigeon 2 that is the robot's gyro: on the robot's CAN bus, in its default
   * orientation, and registered with FaultReporter as the "Pigeon" of the "Gyro" subsystem.
   *
   * @param id the Pigeon's CAN ID
   */
  public GyroIOPigeon2(int id) {
    this(id, RobotConfig.getInstance().getCANBus(), new Pigeon2Configuration(), "Gyro", "Pigeon");
  }

  /**
   * Creates a Pigeon 2.
   *
   * @param id the Pigeon's CAN ID
   * @param canBus the CAN bus that the Pigeon is on
   * @param config the Pigeon's configuration, including its mount pose
   * @param subsystemName the name of the subsystem that the Pigeon is part of, for FaultReporter
   * @param label the Pigeon's label within the subsystem, for FaultReporter
   */
  public GyroIOPigeon2(
      int id, CANBus canBus, Pigeon2Configuration config, String subsystemName, String label) {
    gyro = new Pigeon2(id, canBus);

    // It is critical that devices are successfully configured. The applyAndCheckConfiguration
    // method will apply the configuration, read it back, and verify that it is correct; if not, it
    // retries and, eventually, raises an alert.
    Alert configAlert =
        new Alert(
            subsystemName + label + "ConfigApplication",
            "Failed to apply configuration for " + subsystemName + " " + label + ".",
            Alert.Level.HIGH);
    Phoenix6Util.applyAndCheckConfiguration(gyro, config, configAlert);

    this.yawStatusSignal = this.gyro.getYaw();
    this.yawStatusSignal.setUpdateFrequency(SIGNAL_UPDATE_FREQUENCY_HZ);
    this.pitchStatusSignal = this.gyro.getPitch();
    this.pitchStatusSignal.setUpdateFrequency(SIGNAL_UPDATE_FREQUENCY_HZ);
    this.rollStatusSignal = this.gyro.getRoll();
    this.rollStatusSignal.setUpdateFrequency(SIGNAL_UPDATE_FREQUENCY_HZ);
    // The angular velocities in the projected frame, whose Z axis is aligned with gravity and whose
    // X axis is the Pigeon's heading, are the roll, pitch, and yaw rates at any heading (of the
    // robot, or of a mechanism that the Pigeon is mounted on); so, they latency-compensate the
    // roll, pitch, and yaw below. (The world frame's X and Y axes are fixed, so its X and Y rates
    // are the roll and pitch rates only at a heading of 0.)
    this.angularVelocityXStatusSignal = this.gyro.getAngularVelocityXProj();
    this.angularVelocityXStatusSignal.setUpdateFrequency(SIGNAL_UPDATE_FREQUENCY_HZ);
    this.angularVelocityYStatusSignal = this.gyro.getAngularVelocityYProj();
    this.angularVelocityYStatusSignal.setUpdateFrequency(SIGNAL_UPDATE_FREQUENCY_HZ);
    this.angularVelocityZStatusSignal = this.gyro.getAngularVelocityZProj();
    this.angularVelocityZStatusSignal.setUpdateFrequency(SIGNAL_UPDATE_FREQUENCY_HZ);

    // To improve performance, register all signals with Phoenix6Util. All signals on the entire CAN
    // bus will be refreshed at the same time by Phoenix6Util; so, there is no need to refresh any
    // StatusSignals in this class.
    Phoenix6Util.registerSignals(
        this.gyro.getNetwork(),
        this.yawStatusSignal,
        this.angularVelocityZStatusSignal,
        this.pitchStatusSignal,
        this.rollStatusSignal,
        this.angularVelocityXStatusSignal,
        this.angularVelocityYStatusSignal);

    // FaultReporter checks the Pigeon for faults and registers it with Phoenix6Util, which
    // optimizes the CAN bus utilization of its signals other than those registered above
    FaultReporter.getInstance().registerHardware(subsystemName, label, this.gyro);

    if (Constants.getMode() == Constants.Mode.SIM) {
      this.gyroSim = this.gyro.getSimState();
    } else {
      this.gyroSim = null;
    }
  }

  /**
   * In simulation, sets the source of the Pigeon's simulated state (e.g., the simulation of the
   * mechanism that the Pigeon is mounted on). Every robot loop, updateInputs applies the source's
   * state to the simulated Pigeon. Without a source, the simulated Pigeon reports zero.
   *
   * @param source supplies the simulated Pigeon's state, or null for none
   */
  public void setSimulatedStateSource(Supplier<SimulatedState> source) {
    this.simulatedStateSource = source;
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    // Determine if the Pigeon is still connected (i.e., reachable on the CAN bus). We do this by
    // verifying that none of the status signals for the device report an error.
    inputs.connected =
        connectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(
                this.yawStatusSignal,
                this.angularVelocityZStatusSignal,
                this.pitchStatusSignal,
                this.rollStatusSignal,
                this.angularVelocityXStatusSignal,
                this.angularVelocityYStatusSignal));
    inputs.yaw =
        BaseStatusSignal.getLatencyCompensatedValue(
            this.yawStatusSignal, this.angularVelocityZStatusSignal);
    inputs.pitch =
        BaseStatusSignal.getLatencyCompensatedValue(
            this.pitchStatusSignal, this.angularVelocityYStatusSignal);
    inputs.roll =
        BaseStatusSignal.getLatencyCompensatedValue(
            this.rollStatusSignal, this.angularVelocityXStatusSignal);
    inputs.rollVelocity = this.angularVelocityXStatusSignal.getValue();
    inputs.pitchVelocity = this.angularVelocityYStatusSignal.getValue();
    inputs.yawVelocity = this.angularVelocityZStatusSignal.getValue();

    // The last step in the updateInputs method is to update the simulation.
    if (Constants.getMode() == Constants.Mode.SIM) {
      this.gyroSim.setSupplyVoltage(RobotController.getBatteryVoltage());
      if (this.simulatedStateSource != null) {
        SimulatedState state = this.simulatedStateSource.get();
        // the simulated Pigeon integrates changes to its raw yaw into the yaw that it reports
        this.gyroSim.setRawYaw(state.yawDeg());
        this.gyroSim.setPitch(state.pitchDeg());
        this.gyroSim.setRoll(state.rollDeg());
        this.gyroSim.setAngularVelocityZProj(state.yawRateDegPerSec());
        this.gyroSim.setAngularVelocityYProj(state.pitchRateDegPerSec());
        this.gyroSim.setAngularVelocityXProj(state.rollRateDegPerSec());
      }
    }
  }
}
