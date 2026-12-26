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
 * Compares CANcoder configurations, to verify that the configuration read back from a CANcoder
 * matches the one applied to it (refer to {@link Phoenix6Util#applyAndCheckConfiguration}).
 *
 * <p>A CANcoder stores the magnet offset and the discontinuity point to 1/4096 of a rotation; so, a
 * value that is read back can differ slightly from the one that was applied. The tolerance is a
 * little more than the largest difference measured by reading values back from Phoenix's simulated
 * CANcoder (refer to PhoenixConfigReadbackTest): 0.001 rotations, or 0.36 degrees.
 */
@java.lang.SuppressWarnings({"java:S106"})
public class CANcoderConfigEquality {

  private static final double ROTATION_TOLERANCE = 0.001;

  /**
   * Returns true if the two specified CANcoder configurations are equal; otherwise, false.
   *
   * @param a first CANcoder configuration to compare
   * @param b second CANcoder configuration to compare
   * @return true if the two specified CANcoder configurations are equal; otherwise, false
   */
  public static boolean isEqual(CANcoderConfiguration a, CANcoderConfiguration b) {
    return isEqual(a.MagnetSensor, b.MagnetSensor);
  }

  /**
   * Returns true if the two specified magnet sensor configurations are equal; otherwise, false.
   *
   * @param a first magnet sensor configuration to compare
   * @param b second magnet sensor configuration to compare
   * @return true if the two specified magnet sensor configurations are equal; otherwise, false
   */
  public static boolean isEqual(MagnetSensorConfigs a, MagnetSensorConfigs b) {
    return MathUtil.isNear(
            a.AbsoluteSensorDiscontinuityPoint,
            b.AbsoluteSensorDiscontinuityPoint,
            ROTATION_TOLERANCE)
        && MathUtil.isNear(a.MagnetOffset, b.MagnetOffset, ROTATION_TOLERANCE)
        && a.SensorDirection == b.SensorDirection;
  }

  private CANcoderConfigEquality() {}
}
