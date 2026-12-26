package first.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Tests the main breaker's model against its datasheet: at twice its 120 A rating, it trips after
 * 70 seconds.
 */
class BreakerModelTest {

  private static final double LOOP_PERIOD_SECS = 0.02;

  /** Runs the specified current through the breaker for the specified time, a loop at a time. */
  private static void hold(BreakerModel breaker, double amps, double seconds) {
    for (int i = 0; i < Math.round(seconds / LOOP_PERIOD_SECS); i++) {
      breaker.update(amps, LOOP_PERIOD_SECS);
    }
  }

  @Test
  void atTwiceItsRatingTheBreakerTripsAfterSeventySeconds() {
    BreakerModel breaker = new BreakerModel();

    hold(breaker, 240.0, 69.0);
    assertEquals(69.0 / 70.0, breaker.getDamage(), 1e-6);

    hold(breaker, 240.0, 1.0);
    assertEquals(1.0, breaker.getDamage(), 1e-6);
  }

  @Test
  void currentInEitherDirectionDamagesTheBreaker() {
    BreakerModel breaker = new BreakerModel();

    hold(breaker, -240.0, 35.0);

    assertEquals(0.5, breaker.getDamage(), 1e-6);
  }

  @Test
  void atItsRatingTheBreakerIsNotDamaged() {
    BreakerModel breaker = new BreakerModel();

    hold(breaker, 120.0, 600.0);

    assertEquals(0.0, breaker.getDamage());
  }

  @Test
  void belowItsRatingTheBreakerCoolsWithASixtySecondTimeConstant() {
    BreakerModel breaker = new BreakerModel();
    hold(breaker, 240.0, 35.0);

    hold(breaker, 100.0, 60.0);

    assertEquals(0.5 * Math.exp(-1.0), breaker.getDamage(), 1e-6);
  }

  @Test
  void holdingTheMaximumCurrentForThePeriodBringsDamageToTheMaximum() {
    // the cool breaker over a long period, a warm one over a shorter period, and a hot one over the
    // energy monitor's 3 s horizon
    double[][] damageAndPeriods = {{0.0, 100.0}, {0.5, 10.0}, {0.9, 3.0}};
    for (double[] damageAndPeriod : damageAndPeriods) {
      BreakerModel breaker = new BreakerModel();
      hold(breaker, 240.0, damageAndPeriod[0] * 70.0);
      double periodSecs = damageAndPeriod[1];

      double maxAmps = breaker.calculateMaxCurrent(periodSecs, 0.95);
      hold(breaker, maxAmps, periodSecs);

      assertEquals(0.95, breaker.getDamage(), 1e-6, "starting at " + damageAndPeriod[0]);
    }
  }

  @Test
  void theMaximumCurrentIsZeroOnceTheDamageIsPastTheMaximum() {
    BreakerModel breaker = new BreakerModel();
    hold(breaker, 240.0, 0.96 * 70.0);

    assertEquals(0.0, breaker.calculateMaxCurrent(3.0, 0.95));
  }

  @Test
  void overAVeryLongPeriodTheMaximumCurrentIsTheRating() {
    BreakerModel breaker = new BreakerModel();

    assertEquals(120.0, breaker.calculateMaxCurrent(2.0e6, 0.95));
  }

  @Test
  void overAShortPeriodTheMaximumCurrentIsTheEndOfTheDatasheetCurve() {
    // the datasheet's curve ends at five times the rating, which trips the breaker in 7 s
    BreakerModel breaker = new BreakerModel();

    double maxAmps = breaker.calculateMaxCurrent(3.0, 0.95);

    assertEquals(600.0, maxAmps, 1e-9);
    assertTrue(maxAmps > 120.0);
  }
}
