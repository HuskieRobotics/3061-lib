// Modeled after CANcoderConfigEquality, which follows 254's TalonFXConfigEquality class

package first.lib.phoenix6;

import com.ctre.phoenix6.configs.*;
import org.wpilib.math.util.MathUtil;

/**
 * Compares Pigeon 2 configurations, to verify that the configuration read back from a Pigeon 2
 * matches the one applied to it (refer to {@link Phoenix6Util#applyAndCheckConfiguration}).
 *
 * <p>A Pigeon 2 stores its mount pose and gyro trim slightly rounded; so, a value that is read back
 * can differ slightly from the one that was applied. Each tolerance is a little more than the
 * largest difference measured by reading values back from Phoenix's simulated Pigeon 2 (refer to
 * PhoenixConfigReadbackTest): about 0.0008 degrees for the mount pose and 0.0005 degrees per
 * rotation for the gyro trim.
 */
@java.lang.SuppressWarnings({"java:S106"})
public class Pigeon2ConfigEquality {

  private static final double MOUNT_POSE_TOLERANCE_DEG = 0.001;
  private static final double GYRO_TRIM_TOLERANCE_DEG_PER_ROTATION = 0.001;

  /**
   * Returns true if the two specified Pigeon 2 configurations are equal; otherwise, false.
   *
   * @param a first Pigeon 2 configuration to compare
   * @param b second Pigeon 2 configuration to compare
   * @return true if the two specified Pigeon 2 configurations are equal; otherwise, false
   */
  public static boolean isEqual(Pigeon2Configuration a, Pigeon2Configuration b) {
    return isEqual(a.MountPose, b.MountPose)
        && isEqual(a.GyroTrim, b.GyroTrim)
        && isEqual(a.PigeonFeatures, b.PigeonFeatures);
  }

  /**
   * Returns true if the two specified mount pose configurations are equal; otherwise, false.
   *
   * @param a first mount pose configuration to compare
   * @param b second mount pose configuration to compare
   * @return true if the two specified mount pose configurations are equal; otherwise, false
   */
  public static boolean isEqual(MountPoseConfigs a, MountPoseConfigs b) {
    return MathUtil.isNear(a.MountPoseYaw, b.MountPoseYaw, MOUNT_POSE_TOLERANCE_DEG)
        && MathUtil.isNear(a.MountPosePitch, b.MountPosePitch, MOUNT_POSE_TOLERANCE_DEG)
        && MathUtil.isNear(a.MountPoseRoll, b.MountPoseRoll, MOUNT_POSE_TOLERANCE_DEG);
  }

  /**
   * Returns true if the two specified gyro trim configurations are equal; otherwise, false.
   *
   * @param a first gyro trim configuration to compare
   * @param b second gyro trim configuration to compare
   * @return true if the two specified gyro trim configurations are equal; otherwise, false
   */
  public static boolean isEqual(GyroTrimConfigs a, GyroTrimConfigs b) {
    return MathUtil.isNear(a.GyroScalarX, b.GyroScalarX, GYRO_TRIM_TOLERANCE_DEG_PER_ROTATION)
        && MathUtil.isNear(a.GyroScalarY, b.GyroScalarY, GYRO_TRIM_TOLERANCE_DEG_PER_ROTATION)
        && MathUtil.isNear(a.GyroScalarZ, b.GyroScalarZ, GYRO_TRIM_TOLERANCE_DEG_PER_ROTATION);
  }

  /**
   * Returns true if the two specified Pigeon features configurations are equal; otherwise, false.
   *
   * @param a first Pigeon features configuration to compare
   * @param b second Pigeon features configuration to compare
   * @return true if the two specified Pigeon features configurations are equal; otherwise, false
   */
  public static boolean isEqual(PigeonFeaturesConfigs a, PigeonFeaturesConfigs b) {
    return a.EnableCompass == b.EnableCompass
        && a.DisableTemperatureCompensation == b.DisableTemperatureCompensation
        && a.DisableNoMotionCalibration == b.DisableNoMotionCalibration;
  }

  private Pigeon2ConfigEquality() {}
}
