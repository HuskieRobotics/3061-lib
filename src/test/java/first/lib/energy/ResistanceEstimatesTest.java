package first.lib.energy;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Random;
import org.junit.jupiter.api.Test;

/**
 * Tests that each resistance estimate is fed the right measurements, using the battery and wiring
 * that the simulated BFG models (BFGIOSim): a resting voltage of 12.8 V, a battery resistance of
 * 0.015 ohms, a wiring resistance of 0.005 ohms, and 3 A drawn by everything that isn't a motor.
 */
class ResistanceEstimatesTest {

  private static final double RESTING_VOLTAGE_VOLTS = 12.8;
  private static final double BATTERY_OHMS = 0.015;
  private static final double WIRING_OHMS = 0.005;
  private static final double OTHER_LOADS_AMPS = 3.0;

  /** Returns estimates with the energy monitor's parameters. */
  private static ResistanceEstimates newEstimates() {
    return new ResistanceEstimates(100, 5.0, 0.1, 0.05);
  }

  /**
   * Drives for 3 s, with the motors drawing 10 to 80 A, and updates the estimates with what the BFG
   * and the robot controller measure, with 2 mV of noise in each voltage.
   */
  private static void drive(ResistanceEstimates estimates, boolean bfgConnected) {
    Random random = new Random(3061);
    for (int i = 0; i < 150; i++) {
      double motorAmps = 45.0 + 35.0 * Math.sin(2.0 * Math.PI * i / 50.0);
      double batteryAmps = motorAmps + OTHER_LOADS_AMPS;
      double bfgVolts =
          RESTING_VOLTAGE_VOLTS - BATTERY_OHMS * batteryAmps + 0.002 * random.nextGaussian();
      double controllerVolts =
          RESTING_VOLTAGE_VOLTS
              - (BATTERY_OHMS + WIRING_OHMS) * batteryAmps
              + 0.002 * random.nextGaussian();

      // without the BFG, the robot's current is the sum of the motors' currents
      double robotAmps = bfgConnected ? batteryAmps : motorAmps;
      estimates.update(robotAmps, controllerVolts, bfgConnected, batteryAmps, bfgVolts);
    }
  }

  @Test
  void withTheBFGTheBatteryAndTheWiringAreEachEstimated() {
    ResistanceEstimates estimates = newEstimates();

    drive(estimates, true);

    ResistanceEstimator batteryAndWiring = estimates.getBatteryAndWiring();
    assertTrue(batteryAndWiring.isValid());
    assertEquals(BATTERY_OHMS + WIRING_OHMS, batteryAndWiring.getResistanceOhms(), 0.0005);
    assertEquals(RESTING_VOLTAGE_VOLTS, batteryAndWiring.getRestingVoltageVolts(), 0.01);

    ResistanceEstimator battery = estimates.getBattery();
    assertTrue(battery.isValid());
    assertEquals(BATTERY_OHMS, battery.getResistanceOhms(), 0.0005);
    assertEquals(RESTING_VOLTAGE_VOLTS, battery.getRestingVoltageVolts(), 0.01);

    ResistanceEstimator wiring = estimates.getWiring();
    assertTrue(wiring.isValid());
    assertEquals(WIRING_OHMS, wiring.getResistanceOhms(), 0.0005);
    assertEquals(0.0, wiring.getRestingVoltageVolts(), 0.01);
  }

  @Test
  void withoutTheBFGOnlyTheBatteryAndWiringCombinedAreEstimated() {
    ResistanceEstimates estimates = newEstimates();

    drive(estimates, false);

    assertTrue(estimates.getBatteryAndWiring().isValid());
    assertFalse(estimates.getBattery().isValid());
    assertFalse(estimates.getWiring().isValid());
  }

  @Test
  void withoutTheBFGLoadsThatArentMeasuredShiftTheRestingVoltageButNotTheResistance() {
    // the 3 A that the motors don't account for drops 3 A * 0.02 ohms = 0.06 V across the battery
    // and wiring, which looks like a lower resting voltage
    ResistanceEstimates estimates = newEstimates();

    drive(estimates, false);

    ResistanceEstimator batteryAndWiring = estimates.getBatteryAndWiring();
    assertEquals(BATTERY_OHMS + WIRING_OHMS, batteryAndWiring.getResistanceOhms(), 0.0005);
    assertEquals(
        RESTING_VOLTAGE_VOLTS - OTHER_LOADS_AMPS * (BATTERY_OHMS + WIRING_OHMS),
        batteryAndWiring.getRestingVoltageVolts(),
        0.01);
  }
}
