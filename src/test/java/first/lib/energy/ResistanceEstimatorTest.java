package first.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Random;
import org.junit.jupiter.api.Test;

/**
 * Tests that the resistance estimator recovers a battery's resistance and resting voltage from its
 * current and voltage, using the model V = V0 - R * I, and only accepts plausible fits.
 */
class ResistanceEstimatorTest {

  // the energy monitor's parameters: 2 s of 20 ms samples, at least 5 A of variation in the
  // current, and at most 0.15 ohms for the battery and wiring combined
  private static final int WINDOW_SIZE = 100;
  private static final double MIN_CURRENT_STD_DEV_AMPS = 5.0;
  private static final double MAX_RESISTANCE_OHMS = 0.15;

  // a healthy battery and wiring
  private static final double RESTING_VOLTAGE_VOLTS = 12.8;
  private static final double RESISTANCE_OHMS = 0.02;

  /** The current while driving: 10 to 80 A, varying over a second. */
  private static double drivingAmps(int sample) {
    return 45.0 + 35.0 * Math.sin(2.0 * Math.PI * sample / 50.0);
  }

  /** Feeds the specified number of samples of the battery while driving, with 5 mV of noise. */
  private static void drive(
      ResistanceEstimator estimator, double restingVolts, double ohms, int samples) {
    Random random = new Random(3061);
    for (int i = 0; i < samples; i++) {
      double amps = drivingAmps(i);
      estimator.update(amps, restingVolts - ohms * amps + 0.005 * random.nextGaussian());
    }
  }

  private static ResistanceEstimator newEstimator() {
    return new ResistanceEstimator(WINDOW_SIZE, MIN_CURRENT_STD_DEV_AMPS, MAX_RESISTANCE_OHMS);
  }

  @Test
  void whileDrivingTheResistanceAndRestingVoltageAreRecovered() {
    ResistanceEstimator estimator = newEstimator();

    drive(estimator, RESTING_VOLTAGE_VOLTS, RESISTANCE_OHMS, 150);

    assertTrue(estimator.isValid());
    assertEquals(RESISTANCE_OHMS, estimator.getResistanceOhms(), 0.0005);
    assertEquals(RESTING_VOLTAGE_VOLTS, estimator.getRestingVoltageVolts(), 0.01);
  }

  @Test
  void thereIsNoEstimateUntilTheWindowIsFull() {
    ResistanceEstimator estimator = newEstimator();

    drive(estimator, RESTING_VOLTAGE_VOLTS, RESISTANCE_OHMS, WINDOW_SIZE - 1);
    assertFalse(estimator.isValid());

    estimator.update(drivingAmps(WINDOW_SIZE - 1), RESTING_VOLTAGE_VOLTS);
    assertTrue(estimator.isValid());
  }

  @Test
  void aCurrentThatHardlyVariesGivesNoEstimate() {
    // 28 to 32 A: a standard deviation of 2 A
    ResistanceEstimator estimator = newEstimator();
    for (int i = 0; i < 200; i++) {
      double amps = i % 2 == 0 ? 28.0 : 32.0;
      estimator.update(amps, RESTING_VOLTAGE_VOLTS - RESISTANCE_OHMS * amps);
    }

    assertFalse(estimator.isValid());
  }

  @Test
  void anImplausiblyLargeResistanceIsRejected() {
    ResistanceEstimator estimator = newEstimator();

    drive(estimator, RESTING_VOLTAGE_VOLTS, 0.2, 150);

    assertFalse(estimator.isValid());
  }

  @Test
  void aVoltageThatRisesWithTheCurrentIsRejected() {
    ResistanceEstimator estimator = newEstimator();

    drive(estimator, RESTING_VOLTAGE_VOLTS, -0.02, 150);

    assertFalse(estimator.isValid());
  }

  @Test
  void onceTheRobotIsIdleTheEstimateHolds() {
    ResistanceEstimator estimator = newEstimator();
    drive(estimator, RESTING_VOLTAGE_VOLTS, RESISTANCE_OHMS, 150);

    // the robot stops, drawing 3 A; once the window holds only these samples, the current no
    // longer varies enough to fit
    double idleVolts = RESTING_VOLTAGE_VOLTS - RESISTANCE_OHMS * 3.0;
    for (int i = 0; i < WINDOW_SIZE; i++) {
      estimator.update(3.0, idleVolts);
    }
    double resistanceOhms = estimator.getResistanceOhms();
    double restingVoltageVolts = estimator.getRestingVoltageVolts();

    // the robot sits disabled as the battery's voltage recovers
    for (int i = 0; i < 500; i++) {
      estimator.update(3.0, idleVolts + 0.0002 * i);
    }

    assertTrue(estimator.isValid());
    assertEquals(resistanceOhms, estimator.getResistanceOhms());
    assertEquals(restingVoltageVolts, estimator.getRestingVoltageVolts());
    assertEquals(RESISTANCE_OHMS, resistanceOhms, 0.0005);
  }
}
