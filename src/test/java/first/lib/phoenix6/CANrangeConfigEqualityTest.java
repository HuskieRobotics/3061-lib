package first.lib.phoenix6;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.signals.UpdateModeValue;
import org.junit.jupiter.api.Test;

/**
 * Tests that verifying a CANrange's configuration catches a mistake in the fields that the shooter
 * sets, while tolerating how the CANrange rounds what it stores.
 */
class CANrangeConfigEqualityTest {

  /** A configuration like the shooter's CANrange's. */
  private static CANrangeConfiguration shooterRangeConfig() {
    CANrangeConfiguration config = new CANrangeConfiguration();
    config.ProximityParams.ProximityThreshold = 0.10;
    config.ProximityParams.MinSignalStrengthForValidMeasurement = 2000.0;
    config.ToFParams.UpdateMode = UpdateModeValue.ShortRange100Hz;
    return config;
  }

  @Test
  void identicalConfigurationsAreEqual() {
    assertTrue(CANrangeConfigEquality.isEqual(shooterRangeConfig(), shooterRangeConfig()));
  }

  @Test
  void aProximityThresholdOneCentimeterOffIsCaught() {
    CANrangeConfiguration changed = shooterRangeConfig();
    changed.ProximityParams.ProximityThreshold = 0.11;

    assertFalse(CANrangeConfigEquality.isEqual(shooterRangeConfig(), changed));
  }

  @Test
  void aDifferentMinimumSignalStrengthIsCaught() {
    CANrangeConfiguration changed = shooterRangeConfig();
    changed.ProximityParams.MinSignalStrengthForValidMeasurement = 2010.0;

    assertFalse(CANrangeConfigEquality.isEqual(shooterRangeConfig(), changed));
  }

  @Test
  void aDifferentUpdateModeIsCaught() {
    CANrangeConfiguration changed = shooterRangeConfig();
    changed.ToFParams.UpdateMode = UpdateModeValue.LongRangeUserFreq;

    assertFalse(CANrangeConfigEquality.isEqual(shooterRangeConfig(), changed));
  }

  @Test
  void valuesAsTheCANrangeStoresThemAreEqual() {
    // what Phoenix's simulated CANrange read back for each value applied
    CANrangeConfiguration applied = shooterRangeConfig();
    applied.ProximityParams.ProximityThreshold = 0.1234;
    applied.ProximityParams.MinSignalStrengthForValidMeasurement = 2345.6;
    applied.ToFParams.UpdateFrequency = 43.21;
    CANrangeConfiguration readBack = shooterRangeConfig();
    readBack.ProximityParams.ProximityThreshold = 0.12300000339746475;
    readBack.ProximityParams.MinSignalStrengthForValidMeasurement = 2345.0;
    readBack.ToFParams.UpdateFrequency = 43.0;

    assertTrue(CANrangeConfigEquality.isEqual(applied, readBack));
  }
}
