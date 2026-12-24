package first.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Tests the current budget and the dynamic drive current limit that the energy monitor logs. If the
 * limit is ever applied to the drive motors, a mistake here would cut drive power during a match.
 */
class CurrentBudgetTest {

  // the energy monitor's parameters, from 6328's 2026 robot code: keep the robot controller above
  // 7 V and the breaker below 95% damage over the next 3 s, with 10% headroom, a 190 A cap, and
  // drive limits of at least 5 A in 0.5 A steps
  private static final CurrentBudget budget =
      new CurrentBudget(7.0, 3.0, 0.95, 0.9, 190.0, 5.0, 0.5);

  /** Returns an estimator that has estimated the specified battery and wiring. */
  private static ResistanceEstimator estimateOf(double restingVoltageVolts, double ohms) {
    ResistanceEstimator estimator = new ResistanceEstimator(100, 5.0, 0.15);
    for (int i = 0; i < 100; i++) {
      double amps = i % 2 == 0 ? 10.0 : 80.0;
      estimator.update(amps, restingVoltageVolts - ohms * amps);
    }
    assertTrue(estimator.isValid());
    return estimator;
  }

  private static ResistanceEstimator noEstimateYet() {
    return new ResistanceEstimator(100, 5.0, 0.15);
  }

  @Test
  void beforeTheBatteryIsEstimatedTheBudgetIsTheCapLessHeadroom() {
    // 171 A is the budget that the energy monitor logged in simulation, where the robot sat still
    double batteryMaxAmps = budget.calculateBatteryMaxAmps(noEstimateYet());
    double breakerMaxAmps = budget.calculateBreakerMaxAmps(new BreakerModel());

    assertEquals(190.0, batteryMaxAmps);
    assertEquals(600.0, breakerMaxAmps, 1e-9);
    assertEquals(171.0, budget.calculateTotalAmps(batteryMaxAmps, breakerMaxAmps), 1e-9);
  }

  @Test
  void aHealthyBatteryIsLimitedByTheCap() {
    // 12.8 V and 0.02 ohms: the controller reaches 7 V at (12.8 - 7) / 0.02 = 290 A
    double batteryMaxAmps = budget.calculateBatteryMaxAmps(estimateOf(12.8, 0.02));

    assertEquals(290.0, batteryMaxAmps, 1e-6);
    assertEquals(190.0, budget.calculateTotalAmps(batteryMaxAmps, 600.0));
  }

  @Test
  void aWeakBatteryLowersTheBudget() {
    // 12.5 V and 0.05 ohms: (12.5 - 7) / 0.05 = 110 A, less 10% headroom
    double batteryMaxAmps = budget.calculateBatteryMaxAmps(estimateOf(12.5, 0.05));

    assertEquals(110.0, batteryMaxAmps, 1e-6);
    assertEquals(99.0, budget.calculateTotalAmps(batteryMaxAmps, 600.0), 1e-6);
  }

  @Test
  void aBatteryRestingBelowTheMinimumVoltageHasNoBudget() {
    double batteryMaxAmps = budget.calculateBatteryMaxAmps(estimateOf(6.5, 0.02));

    assertEquals(0.0, batteryMaxAmps);
    assertEquals(0.0, budget.calculateTotalAmps(batteryMaxAmps, 600.0));
  }

  @Test
  void aBreakerCloseToTrippingLowersTheBudget() {
    // 240 A for 65.8 s brings the breaker to 94% damage; holding 201 A for the next 3 s would
    // bring it to 95%, according to the datasheet's curve
    BreakerModel breaker = new BreakerModel();
    breaker.update(240.0, 65.8);
    double breakerMaxAmps = budget.calculateBreakerMaxAmps(breaker);
    double batteryMaxAmps = budget.calculateBatteryMaxAmps(estimateOf(12.8, 0.02));

    assertEquals(201.0, breakerMaxAmps, 1.0);
    assertEquals(
        breakerMaxAmps * 0.9, budget.calculateTotalAmps(batteryMaxAmps, breakerMaxAmps), 1e-9);
  }

  @Test
  void theDriveMotorsGetWhatEverythingElseLeaves() {
    // 60 A in all, 30 A of it the drive motors': 171 - 30 = 141 A for the four drive motors, or
    // 35.25 A each, rounded down to 35 A
    double driveBudgetAmps = budget.calculateDriveAmps(171.0, 60.0, 30.0);

    assertEquals(141.0, driveBudgetAmps);
    assertEquals(35.0, budget.calculateDriveLimitAmps(driveBudgetAmps, 4));
  }

  @Test
  void theDriveLimitIsRoundedDownToHalfAnAmp() {
    assertEquals(35.5, budget.calculateDriveLimitAmps(142.0, 4));
    assertEquals(35.0, budget.calculateDriveLimitAmps(141.96, 4));
  }

  @Test
  void regeneratingDriveMotorsDontShrinkTheirBudget() {
    // the drive motors regenerate 20 A while everything else draws 30 A: the robot draws 10 A
    assertEquals(141.0, budget.calculateDriveAmps(171.0, 10.0, -20.0));
  }

  @Test
  void whenEverythingElseUsesTheWholeBudgetEachDriveMotorGetsTheMinimum() {
    double driveBudgetAmps = budget.calculateDriveAmps(171.0, 200.0, 10.0);

    assertEquals(0.0, driveBudgetAmps);
    assertEquals(5.0, budget.calculateDriveLimitAmps(driveBudgetAmps, 4));
  }
}
