package first.lib.energy;

/**
 * Calculates how much current the robot can draw without browning out or tripping the main breaker,
 * and how much of that is left for the drive motors (a dynamic drive current limit).
 *
 * <p>The budget is the lower of two limits, less some headroom, and capped:
 *
 * <ul>
 *   <li>the battery's limit: the current at which the robot controller's voltage would fall to the
 *       minimum allowed voltage, based on the estimated resistance and resting voltage of the
 *       battery and wiring combined (see {@link ResistanceEstimator}); and
 *   <li>the breaker's limit: the current that the main breaker can carry for the next few seconds
 *       without its modeled damage reaching the maximum allowed (see {@link BreakerModel}).
 * </ul>
 *
 * <p>The drive motors get the budget less the current of everything else, divided among them,
 * rounded down to a step, and no less than a minimum.
 *
 * <p>The approach and the parameters that EnergyMonitor uses are from 6328's 2026 robot code.
 */
public class CurrentBudget {
  private final double minAllowedVoltageVolts;
  private final double breakerHorizonSecs;
  private final double maxBreakerDamage;
  private final double headroom;
  private final double maxBudgetAmps;
  private final double minDriveLimitAmps;
  private final double driveLimitStepAmps;

  /**
   * Creates a current budget with the specified parameters.
   *
   * @param minAllowedVoltageVolts the lowest voltage that the robot controller should see; it
   *     should be above the robot controller's brownout voltage
   * @param breakerHorizonSecs how far ahead the main breaker's limit looks, in seconds
   * @param maxBreakerDamage the most damage that the main breaker's model may reach, from 0 to 1
   * @param headroom the fraction of the lower limit that is budgeted (e.g., 0.9 for 10% headroom)
   * @param maxBudgetAmps the largest budget, which also applies until the battery has been
   *     estimated
   * @param minDriveLimitAmps the lowest current limit for each drive motor
   * @param driveLimitStepAmps the step to which each drive motor's current limit is rounded down
   */
  public CurrentBudget(
      double minAllowedVoltageVolts,
      double breakerHorizonSecs,
      double maxBreakerDamage,
      double headroom,
      double maxBudgetAmps,
      double minDriveLimitAmps,
      double driveLimitStepAmps) {
    this.minAllowedVoltageVolts = minAllowedVoltageVolts;
    this.breakerHorizonSecs = breakerHorizonSecs;
    this.maxBreakerDamage = maxBreakerDamage;
    this.headroom = headroom;
    this.maxBudgetAmps = maxBudgetAmps;
    this.minDriveLimitAmps = minDriveLimitAmps;
    this.driveLimitStepAmps = driveLimitStepAmps;
  }

  /**
   * Returns the battery's limit: the current at which the robot controller's voltage would fall to
   * the minimum allowed voltage. Until the battery and wiring have been estimated, this is the
   * largest budget.
   *
   * @param batteryAndWiring the estimator of the battery and wiring combined
   * @return the battery's limit in amps; 0 if the resting voltage is already below the minimum
   */
  public double calculateBatteryMaxAmps(ResistanceEstimator batteryAndWiring) {
    if (!batteryAndWiring.isValid()) {
      return maxBudgetAmps;
    }
    return Math.max(
        0.0,
        (batteryAndWiring.getRestingVoltageVolts() - minAllowedVoltageVolts)
            / batteryAndWiring.getResistanceOhms());
  }

  /**
   * Returns the breaker's limit: the current that the main breaker can carry for the next few
   * seconds without its modeled damage reaching the maximum allowed.
   *
   * @param breaker the main breaker's model
   * @return the breaker's limit in amps
   */
  public double calculateBreakerMaxAmps(BreakerModel breaker) {
    return breaker.calculateMaxCurrent(breakerHorizonSecs, maxBreakerDamage);
  }

  /**
   * Returns the robot's budget: the lower of the battery's and the breaker's limits, less the
   * headroom, and no more than the largest budget.
   *
   * @param batteryMaxAmps the battery's limit in amps
   * @param breakerMaxAmps the breaker's limit in amps
   * @return the budget in amps
   */
  public double calculateTotalAmps(double batteryMaxAmps, double breakerMaxAmps) {
    return Math.min(Math.min(batteryMaxAmps, breakerMaxAmps) * headroom, maxBudgetAmps);
  }

  /**
   * Returns the drive motors' share of the budget: whatever is left after the current of everything
   * else in this robot loop.
   *
   * @param budgetAmps the robot's budget in amps
   * @param robotAmps the robot's total current in this loop, in amps
   * @param driveAmps the drive motors' current in this loop, in amps; negative while they
   *     regenerate
   * @return the drive motors' budget in amps; 0 if everything else uses the whole budget
   */
  public double calculateDriveAmps(double budgetAmps, double robotAmps, double driveAmps) {
    return Math.max(0.0, budgetAmps - (robotAmps - driveAmps));
  }

  /**
   * Returns the current limit for each drive motor: the drive motors' budget divided among them, no
   * less than the minimum, and rounded down to the step.
   *
   * @param driveBudgetAmps the drive motors' budget in amps
   * @param driveMotorCount the number of drive motors
   * @return each drive motor's current limit in amps
   */
  public double calculateDriveLimitAmps(double driveBudgetAmps, int driveMotorCount) {
    double limitAmps = Math.max(driveBudgetAmps / driveMotorCount, minDriveLimitAmps);
    return Math.floor(limitAmps / driveLimitStepAmps) * driveLimitStepAmps;
  }
}
