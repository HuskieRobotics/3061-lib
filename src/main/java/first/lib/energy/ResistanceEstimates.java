package first.lib.energy;

/**
 * Estimates the resistances of the robot's power system: the battery, the wiring, and the two
 * combined. Each is a {@link ResistanceEstimator}.
 *
 * <p>The Battery Fuel Gauge (BFG) measures the current, and the voltage where it connects; the
 * robot controller measures the voltage at its power input. Each estimate covers the path between
 * two of these measurements:
 *
 * <ul>
 *   <li>the battery: the battery's internal resistance, and the cables and connections between the
 *       battery and the BFG. It's estimated from the BFG's voltage and current.
 *   <li>the wiring: the path from the BFG to the robot controller that all of the robot's current
 *       flows through: the main cables (e.g., 6 AWG) and their connectors, the main breaker, and
 *       the power distribution panel. It's estimated from the difference between the robot
 *       controller's and the BFG's voltages, which is the voltage dropped across this path, and the
 *       BFG's current. Since the controller's voltage is the BFG's voltage less the wiring's
 *       resistance times the current, fitting the difference against the current yields the
 *       wiring's resistance.
 *   <li>the battery and wiring combined: estimated from the robot controller's voltage and the
 *       robot's total current. Brownouts depend on these. This estimate doesn't require the BFG.
 *       Without it, the total current is the sum of the motors' currents; loads that aren't
 *       measured then shift the resting voltage, but not the resistance.
 * </ul>
 *
 * <p>The wires from the power distribution panel to the robot controller, and their fuse or
 * breaker, carry only the robot controller's own current, which barely varies. So, the voltage that
 * they drop isn't part of any estimated resistance; it slightly lowers the resting voltages of the
 * wiring's and the combined estimates.
 */
public class ResistanceEstimates {
  private final ResistanceEstimator batteryAndWiring;
  private final ResistanceEstimator battery;
  private final ResistanceEstimator wiring;

  /**
   * Creates the estimates.
   *
   * @param windowSize the number of most recent samples that each estimate fits
   * @param minCurrentStdDevAmps the minimum standard deviation of the current within the window for
   *     a fit to be accepted
   * @param maxBatteryResistanceOhms the largest plausible resistance of the battery
   * @param maxWiringResistanceOhms the largest plausible resistance of the wiring
   */
  public ResistanceEstimates(
      int windowSize,
      double minCurrentStdDevAmps,
      double maxBatteryResistanceOhms,
      double maxWiringResistanceOhms) {
    batteryAndWiring =
        new ResistanceEstimator(
            windowSize, minCurrentStdDevAmps, maxBatteryResistanceOhms + maxWiringResistanceOhms);
    battery = new ResistanceEstimator(windowSize, minCurrentStdDevAmps, maxBatteryResistanceOhms);
    wiring = new ResistanceEstimator(windowSize, minCurrentStdDevAmps, maxWiringResistanceOhms);
  }

  /**
   * Adds this robot loop's measurements to the estimates. The battery's and the wiring's estimates
   * are only updated while the BFG is connected.
   *
   * @param robotAmps the robot's total current: the BFG's current if it is connected; otherwise,
   *     the sum of the motors' currents
   * @param controllerVoltageVolts the voltage measured by the robot controller
   * @param bfgConnected true if the BFG is connected
   * @param bfgAmps the current measured by the BFG
   * @param bfgVoltageVolts the voltage measured by the BFG
   */
  public void update(
      double robotAmps,
      double controllerVoltageVolts,
      boolean bfgConnected,
      double bfgAmps,
      double bfgVoltageVolts) {
    batteryAndWiring.update(robotAmps, controllerVoltageVolts);
    if (bfgConnected) {
      battery.update(bfgAmps, bfgVoltageVolts);
      wiring.update(bfgAmps, controllerVoltageVolts - bfgVoltageVolts);
    }
  }

  /**
   * Returns the estimate of the battery and wiring combined.
   *
   * @return the estimator of the battery and wiring combined
   */
  public ResistanceEstimator getBatteryAndWiring() {
    return batteryAndWiring;
  }

  /**
   * Returns the estimate of the battery.
   *
   * @return the estimator of the battery
   */
  public ResistanceEstimator getBattery() {
    return battery;
  }

  /**
   * Returns the estimate of the wiring. Its resting voltage is the voltage dropped across the
   * wiring with no current: about 0, or slightly less, because of the voltage that the wires to the
   * robot controller drop.
   *
   * @return the estimator of the wiring
   */
  public ResistanceEstimator getWiring() {
    return wiring;
  }
}
