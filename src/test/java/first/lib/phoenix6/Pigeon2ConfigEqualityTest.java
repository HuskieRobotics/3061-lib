package first.lib.phoenix6;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.Pigeon2Configuration;
import org.junit.jupiter.api.Test;

/**
 * Tests that verifying a Pigeon 2's configuration catches a wrong mount pose, which would tilt
 * every angle the Pigeon reports (e.g., a mechanism's), while tolerating how the Pigeon rounds what
 * it stores.
 */
class Pigeon2ConfigEqualityTest {

  /** A configuration like that of a Pigeon mounted on its side on a mechanism. */
  private static Pigeon2Configuration mechanismPigeonConfig() {
    Pigeon2Configuration config = new Pigeon2Configuration();
    config.MountPose.MountPoseYaw = 90.0;
    config.MountPose.MountPosePitch = 0.0;
    config.MountPose.MountPoseRoll = -90.0;
    config.GyroTrim.GyroScalarZ = 1.5;
    return config;
  }

  @Test
  void identicalConfigurationsAreEqual() {
    assertTrue(Pigeon2ConfigEquality.isEqual(mechanismPigeonConfig(), mechanismPigeonConfig()));
  }

  @Test
  void aMountPoseOffByATenthOfADegreeIsCaught() {
    Pigeon2Configuration changed = mechanismPigeonConfig();
    changed.MountPose.MountPoseRoll = -90.1;

    assertFalse(Pigeon2ConfigEquality.isEqual(mechanismPigeonConfig(), changed));
  }

  @Test
  void aDifferentGyroTrimIsCaught() {
    Pigeon2Configuration changed = mechanismPigeonConfig();
    changed.GyroTrim.GyroScalarZ = 1.6;

    assertFalse(Pigeon2ConfigEquality.isEqual(mechanismPigeonConfig(), changed));
  }

  @Test
  void aDifferentFeatureIsCaught() {
    Pigeon2Configuration changed = mechanismPigeonConfig();
    changed.PigeonFeatures.DisableNoMotionCalibration = true;

    assertFalse(Pigeon2ConfigEquality.isEqual(mechanismPigeonConfig(), changed));
  }

  @Test
  void aMountPoseAsThePigeonStoresItIsEqual() {
    // Phoenix's simulated Pigeon 2 read back 284.6522216796875 for 284.6516542624189
    Pigeon2Configuration applied = mechanismPigeonConfig();
    applied.MountPose.MountPoseYaw = 284.6516542624189;
    Pigeon2Configuration readBack = mechanismPigeonConfig();
    readBack.MountPose.MountPoseYaw = 284.6522216796875;

    assertTrue(Pigeon2ConfigEquality.isEqual(applied, readBack));
  }
}
