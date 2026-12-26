// Copyright (c) 2023 FRC 254
// https://github.com/Team254/FRC-2023-Public
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.
//
// Modeled after 254's TalonFXConfigEquality class

package first.lib.phoenix6;

import com.ctre.phoenix6.configs.*;
import org.wpilib.math.util.MathUtil;

/**
 * Compares CANrange configurations, to verify that the configuration read back from a CANrange
 * matches the one applied to it (refer to {@link Phoenix6Util#applyAndCheckConfiguration}).
 *
 * <p>A CANrange stores each value with limited precision; so, a value that is read back can differ
 * slightly from the one that was applied. Each comparison's tolerance is a little more than the
 * largest difference measured by reading values back from Phoenix's simulated CANrange (refer to
 * PhoenixConfigReadbackTest).
 */
@java.lang.SuppressWarnings({"java:S106"})
public class CANrangeConfigEquality {

  // the field of view is stored to about six significant digits; so, it is compared relative to
  // its size
  private static final double RELATIVE_TOLERANCE = 1e-5;

  // the proximity threshold and hysteresis are stored to 0.001 m
  private static final double DISTANCE_TOLERANCE_METERS = 0.001;

  // the minimum signal strength is stored as a whole number
  private static final double SIGNAL_STRENGTH_TOLERANCE = 2.0;

  // the update frequency is stored to 1 Hz
  private static final double UPDATE_FREQUENCY_TOLERANCE_HZ = 1.0;

  /**
   * Returns true if the two specified CANrange configurations are equal; otherwise, false.
   *
   * @param a first CANrange configuration to compare
   * @param b second CANrange configuration to compare
   * @return true if the two specified CANrange configurations are equal; otherwise, false
   */
  public static boolean isEqual(CANrangeConfiguration a, CANrangeConfiguration b) {
    return isEqual(a.FovParams, b.FovParams)
        && isEqual(a.ProximityParams, b.ProximityParams)
        && isEqual(a.ToFParams, b.ToFParams);
  }

  /**
   * Returns true if the two specified FoV params configurations are equal; otherwise, false.
   *
   * @param a first FoV params configuration to compare
   * @param b second FoV params configuration to compare
   * @return true if the two specified FoV params configurations are equal; otherwise, false
   */
  public static boolean isEqual(FovParamsConfigs a, FovParamsConfigs b) {
    return isNearRelative(a.FOVCenterX, b.FOVCenterX)
        && isNearRelative(a.FOVCenterY, b.FOVCenterY)
        && isNearRelative(a.FOVRangeX, b.FOVRangeX)
        && isNearRelative(a.FOVRangeY, b.FOVRangeY);
  }

  /**
   * Returns true if the two specified Proximity params configurations are equal; otherwise, false.
   *
   * @param a first Proximity params configuration to compare
   * @param b second Proximity params configuration to compare
   * @return true if the two specified Proximity params configurations are equal; otherwise, false
   */
  public static boolean isEqual(ProximityParamsConfigs a, ProximityParamsConfigs b) {
    return MathUtil.isNear(
            a.MinSignalStrengthForValidMeasurement,
            b.MinSignalStrengthForValidMeasurement,
            SIGNAL_STRENGTH_TOLERANCE)
        && MathUtil.isNear(a.ProximityHysteresis, b.ProximityHysteresis, DISTANCE_TOLERANCE_METERS)
        && MathUtil.isNear(a.ProximityThreshold, b.ProximityThreshold, DISTANCE_TOLERANCE_METERS);
  }

  /**
   * Returns true if the two specified ToF params configurations are equal; otherwise, false.
   *
   * @param a first ToF params configuration to compare
   * @param b second ToF params configuration to compare
   * @return true if the two specified ToF params configurations are equal; otherwise, false
   */
  public static boolean isEqual(ToFParamsConfigs a, ToFParamsConfigs b) {
    return MathUtil.isNear(a.UpdateFrequency, b.UpdateFrequency, UPDATE_FREQUENCY_TOLERANCE_HZ)
        && a.UpdateMode == b.UpdateMode;
  }

  /**
   * Returns true if the two values differ by at most RELATIVE_TOLERANCE of the larger one's size.
   */
  private static boolean isNearRelative(double a, double b) {
    return Math.abs(a - b) <= RELATIVE_TOLERANCE * Math.max(Math.abs(a), Math.abs(b));
  }

  private CANrangeConfigEquality() {}
}
