package first.lib.phoenix6;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import org.junit.jupiter.api.Test;

/**
 * Tests that verifying a CANcoder's configuration catches a wrong magnet offset, which would shift
 * every angle the CANcoder reports (e.g., the arm's), while tolerating how the CANcoder rounds what
 * it stores.
 */
class CANcoderConfigEqualityTest {

  /** A configuration like the arm's CANcoder's. */
  private static CANcoderConfiguration armEncoderConfig() {
    CANcoderConfiguration config = new CANcoderConfiguration();
    config.MagnetSensor.MagnetOffset = 0.25;
    config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
    config.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;
    return config;
  }

  @Test
  void identicalConfigurationsAreEqual() {
    assertTrue(CANcoderConfigEquality.isEqual(armEncoderConfig(), armEncoderConfig()));
  }

  @Test
  void aMagnetOffsetOneDegreeOffIsCaught() {
    CANcoderConfiguration changed = armEncoderConfig();
    changed.MagnetSensor.MagnetOffset = 0.25 + 1.0 / 360.0;

    assertFalse(CANcoderConfigEquality.isEqual(armEncoderConfig(), changed));
  }

  @Test
  void aDifferentDiscontinuityPointIsCaught() {
    CANcoderConfiguration changed = armEncoderConfig();
    changed.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.51;

    assertFalse(CANcoderConfigEquality.isEqual(armEncoderConfig(), changed));
  }

  @Test
  void aDifferentSensorDirectionIsCaught() {
    CANcoderConfiguration changed = armEncoderConfig();
    changed.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;

    assertFalse(CANcoderConfigEquality.isEqual(armEncoderConfig(), changed));
  }

  @Test
  void aMagnetOffsetAsTheCANcoderStoresItIsEqual() {
    // the CANcoder stores the offset to 1/4096 of a rotation; Phoenix's simulated CANcoder read
    // back 0.123291015625 for 0.1234567
    CANcoderConfiguration applied = armEncoderConfig();
    applied.MagnetSensor.MagnetOffset = 0.1234567;
    CANcoderConfiguration readBack = armEncoderConfig();
    readBack.MagnetSensor.MagnetOffset = 0.123291015625;

    assertTrue(CANcoderConfigEquality.isEqual(applied, readBack));
  }
}
