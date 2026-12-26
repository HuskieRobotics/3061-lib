// Copyright (c) 2023 FRC 254
// https://github.com/Team254/FRC-2023-Public
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

// adapted for 3061-lib: compares every field that the IO classes set, with tolerances that match
// how precisely a TalonFX stores each one

package first.lib.phoenix6;

import com.ctre.phoenix6.configs.*;
import org.wpilib.math.util.MathUtil;

/**
 * Compares TalonFX configurations, to verify that the configuration read back from a TalonFX
 * matches the one applied to it (refer to {@link Phoenix6Util#applyAndCheckConfiguration}).
 *
 * <p>A TalonFX stores each value with limited precision; so, a value that is read back can differ
 * slightly from the one that was applied. Each comparison's tolerance is a little more than the
 * largest difference measured by reading values back from Phoenix's simulated TalonFX (refer to
 * PhoenixConfigReadbackTest), and less than a difference that matters (e.g., kS of 0.10 V and 0.11
 * V).
 */
@java.lang.SuppressWarnings({"java:S106"})
public class TalonFXConfigEquality {

  // gains, gear ratios, positions, and Motion Magic values are stored to about six significant
  // digits; so, they are compared relative to their size
  private static final double RELATIVE_TOLERANCE = 1e-5;

  // kS and kG are stored to 1/1024 (of a volt, or of an amp for torque-current control)
  private static final double STATIC_GAIN_TOLERANCE = 0.001;

  // duty cycles, the supply voltage's time constant, the duty-cycle and voltage ramp periods, and
  // the rotor offset are stored to about 0.001
  private static final double FINE_TOLERANCE = 0.001;

  // peak voltages are stored to about 0.01 V
  private static final double VOLTAGE_TOLERANCE_VOLTS = 0.02;

  // current limits and torque currents are stored to 0.1 A
  private static final double CURRENT_TOLERANCE_AMPS = 0.1;

  // the supply current's lower limit is stored to 1 A
  private static final double LOWER_CURRENT_LIMIT_TOLERANCE_AMPS = 1.0;

  // the time before the supply current is lowered and the torque ramp periods are stored to 0.01 s
  private static final double COARSE_TIME_TOLERANCE_SECS = 0.02;

  /**
   * Returns true if the two specified TalonFX configurations are equal; otherwise, false.
   *
   * @param a first TalonFX configuration to compare
   * @param b second TalonFX configuration to compare
   * @return true if the two specified TalonFX configurations are equal; otherwise, false
   */
  public static boolean isEqual(TalonFXConfiguration a, TalonFXConfiguration b) {
    return isEqual(a.Slot0, b.Slot0)
        && isEqual(a.Slot1, b.Slot1)
        && isEqual(a.Slot2, b.Slot2)
        && isEqual(a.MotorOutput, b.MotorOutput)
        && isEqual(a.CurrentLimits, b.CurrentLimits)
        && isEqual(a.Voltage, b.Voltage)
        && isEqual(a.TorqueCurrent, b.TorqueCurrent)
        && isEqual(a.Feedback, b.Feedback)
        && isEqual(a.OpenLoopRamps, b.OpenLoopRamps)
        && isEqual(a.ClosedLoopRamps, b.ClosedLoopRamps)
        && isEqual(a.HardwareLimitSwitch, b.HardwareLimitSwitch)
        && isEqual(a.Audio, b.Audio)
        && isEqual(a.SoftwareLimitSwitch, b.SoftwareLimitSwitch)
        && isEqual(a.MotionMagic, b.MotionMagic);
  }

  /**
   * Returns true if the two specified slot 0 configurations are equal; otherwise, false.
   *
   * @param a first slot 0 configuration to compare
   * @param b second slot 0 configuration to compare
   * @return true if the two specified slot 0 configurations are equal; otherwise, false
   */
  public static boolean isEqual(Slot0Configs a, Slot0Configs b) {
    return isNearRelative(a.kP, b.kP)
        && isNearRelative(a.kI, b.kI)
        && isNearRelative(a.kD, b.kD)
        && isNearRelative(a.kV, b.kV)
        && isNearRelative(a.kA, b.kA)
        && MathUtil.isNear(a.kS, b.kS, STATIC_GAIN_TOLERANCE)
        && MathUtil.isNear(a.kG, b.kG, STATIC_GAIN_TOLERANCE)
        && a.GravityType.value == b.GravityType.value;
  }

  /**
   * Returns true if the two specified slot 1 configurations are equal; otherwise, false.
   *
   * @param a first slot 1 configuration to compare
   * @param b second slot 1 configuration to compare
   * @return true if the two specified slot 1 configurations are equal; otherwise, false
   */
  public static boolean isEqual(Slot1Configs a, Slot1Configs b) {
    return isNearRelative(a.kP, b.kP)
        && isNearRelative(a.kI, b.kI)
        && isNearRelative(a.kD, b.kD)
        && isNearRelative(a.kV, b.kV)
        && isNearRelative(a.kA, b.kA)
        && MathUtil.isNear(a.kS, b.kS, STATIC_GAIN_TOLERANCE)
        && MathUtil.isNear(a.kG, b.kG, STATIC_GAIN_TOLERANCE)
        && a.GravityType.value == b.GravityType.value;
  }

  /**
   * Returns true if the two specified slot 2 configurations are equal; otherwise, false.
   *
   * @param a first slot 2 configuration to compare
   * @param b second slot 2 configuration to compare
   * @return true if the two specified slot 2 configurations are equal; otherwise, false
   */
  public static boolean isEqual(Slot2Configs a, Slot2Configs b) {
    return isNearRelative(a.kP, b.kP)
        && isNearRelative(a.kI, b.kI)
        && isNearRelative(a.kD, b.kD)
        && isNearRelative(a.kV, b.kV)
        && isNearRelative(a.kA, b.kA)
        && MathUtil.isNear(a.kS, b.kS, STATIC_GAIN_TOLERANCE)
        && MathUtil.isNear(a.kG, b.kG, STATIC_GAIN_TOLERANCE)
        && a.GravityType.value == b.GravityType.value;
  }

  /**
   * Returns true if the two specified motor output configurations are equal; otherwise, false.
   *
   * @param a first motor output configuration to compare
   * @param b second motor output configuration to compare
   * @return true if the two specified motor output configurations are equal; otherwise, false
   */
  public static boolean isEqual(MotorOutputConfigs a, MotorOutputConfigs b) {
    return a.Inverted.value == b.Inverted.value
        && a.NeutralMode.value == b.NeutralMode.value
        && MathUtil.isNear(a.DutyCycleNeutralDeadband, b.DutyCycleNeutralDeadband, FINE_TOLERANCE)
        && MathUtil.isNear(a.PeakForwardDutyCycle, b.PeakForwardDutyCycle, FINE_TOLERANCE)
        && MathUtil.isNear(a.PeakReverseDutyCycle, b.PeakReverseDutyCycle, FINE_TOLERANCE);
  }

  /**
   * Returns true if the two specified current limits configurations are equal; otherwise, false.
   *
   * @param a first current limits configuration to compare
   * @param b second current limits configuration to compare
   * @return true if the two specified current limits configurations are equal; otherwise, false
   */
  public static boolean isEqual(CurrentLimitsConfigs a, CurrentLimitsConfigs b) {
    return MathUtil.isNear(a.StatorCurrentLimit, b.StatorCurrentLimit, CURRENT_TOLERANCE_AMPS)
        && MathUtil.isNear(a.SupplyCurrentLimit, b.SupplyCurrentLimit, CURRENT_TOLERANCE_AMPS)
        && MathUtil.isNear(
            a.SupplyCurrentLowerLimit,
            b.SupplyCurrentLowerLimit,
            LOWER_CURRENT_LIMIT_TOLERANCE_AMPS)
        && MathUtil.isNear(
            a.SupplyCurrentLowerTime, b.SupplyCurrentLowerTime, COARSE_TIME_TOLERANCE_SECS)
        && a.StatorCurrentLimitEnable == b.StatorCurrentLimitEnable
        && a.SupplyCurrentLimitEnable == b.SupplyCurrentLimitEnable;
  }

  /**
   * Returns true if the two specified voltage configurations are equal; otherwise, false.
   *
   * @param a first voltage configuration to compare
   * @param b second voltage configuration to compare
   * @return true if the two specified voltage configurations are equal; otherwise, false
   */
  public static boolean isEqual(VoltageConfigs a, VoltageConfigs b) {
    return MathUtil.isNear(a.SupplyVoltageTimeConstant, b.SupplyVoltageTimeConstant, FINE_TOLERANCE)
        && MathUtil.isNear(a.PeakForwardVoltage, b.PeakForwardVoltage, VOLTAGE_TOLERANCE_VOLTS)
        && MathUtil.isNear(a.PeakReverseVoltage, b.PeakReverseVoltage, VOLTAGE_TOLERANCE_VOLTS);
  }

  /**
   * Returns true if the two specified torque current configurations are equal; otherwise, false.
   *
   * @param a first torque current configuration to compare
   * @param b second torque current configuration to compare
   * @return true if the two specified torque current configurations are equal; otherwise, false
   */
  public static boolean isEqual(TorqueCurrentConfigs a, TorqueCurrentConfigs b) {
    return MathUtil.isNear(
            a.PeakForwardTorqueCurrent, b.PeakForwardTorqueCurrent, CURRENT_TOLERANCE_AMPS)
        && MathUtil.isNear(
            a.PeakReverseTorqueCurrent, b.PeakReverseTorqueCurrent, CURRENT_TOLERANCE_AMPS)
        && MathUtil.isNear(
            a.TorqueNeutralDeadband, b.TorqueNeutralDeadband, CURRENT_TOLERANCE_AMPS);
  }

  /**
   * Returns true if the two specified feedback configurations are equal; otherwise, false.
   *
   * @param a first feedback configuration to compare
   * @param b second feedback configuration to compare
   * @return true if the two specified feedback configurations are equal; otherwise, false
   */
  public static boolean isEqual(FeedbackConfigs a, FeedbackConfigs b) {
    return MathUtil.isNear(a.FeedbackRotorOffset, b.FeedbackRotorOffset, FINE_TOLERANCE)
        && isNearRelative(a.SensorToMechanismRatio, b.SensorToMechanismRatio)
        && isNearRelative(a.RotorToSensorRatio, b.RotorToSensorRatio)
        && a.FeedbackSensorSource.value == b.FeedbackSensorSource.value
        && a.FeedbackRemoteSensorID == b.FeedbackRemoteSensorID;
  }

  /**
   * Returns true if the two specified open loop ramps configurations are equal; otherwise, false.
   *
   * @param a first open loop ramps configuration to compare
   * @param b second open loop ramps configuration to compare
   * @return true if the two specified open loop ramps configurations are equal; otherwise, false
   */
  public static boolean isEqual(OpenLoopRampsConfigs a, OpenLoopRampsConfigs b) {
    return MathUtil.isNear(
            a.DutyCycleOpenLoopRampPeriod, b.DutyCycleOpenLoopRampPeriod, FINE_TOLERANCE)
        && MathUtil.isNear(a.VoltageOpenLoopRampPeriod, b.VoltageOpenLoopRampPeriod, FINE_TOLERANCE)
        && MathUtil.isNear(
            a.TorqueOpenLoopRampPeriod, b.TorqueOpenLoopRampPeriod, COARSE_TIME_TOLERANCE_SECS);
  }

  /**
   * Returns true if the two specified closed loop ramps configurations are equal; otherwise, false.
   *
   * @param a first closed loop ramps configuration to compare
   * @param b second closed loop ramps configuration to compare
   * @return true if the two specified closed loop ramps configurations are equal; otherwise, false
   */
  public static boolean isEqual(ClosedLoopRampsConfigs a, ClosedLoopRampsConfigs b) {
    return MathUtil.isNear(
            a.DutyCycleClosedLoopRampPeriod, b.DutyCycleClosedLoopRampPeriod, FINE_TOLERANCE)
        && MathUtil.isNear(
            a.VoltageClosedLoopRampPeriod, b.VoltageClosedLoopRampPeriod, FINE_TOLERANCE)
        && MathUtil.isNear(
            a.TorqueClosedLoopRampPeriod, b.TorqueClosedLoopRampPeriod, COARSE_TIME_TOLERANCE_SECS);
  }

  /**
   * Returns true if the two specified hardware limit switch configurations are equal; otherwise,
   * false.
   *
   * @param a first hardware limit switch configuration to compare
   * @param b second hardware limit switch configuration to compare
   * @return true if the two specified hardware limit switch configurations are equal; otherwise,
   *     false
   */
  public static boolean isEqual(HardwareLimitSwitchConfigs a, HardwareLimitSwitchConfigs b) {
    return a.ForwardLimitAutosetPositionEnable == b.ForwardLimitAutosetPositionEnable
        && a.ForwardLimitEnable == b.ForwardLimitEnable
        && a.ReverseLimitAutosetPositionEnable == b.ReverseLimitAutosetPositionEnable
        && a.ReverseLimitEnable == b.ReverseLimitEnable
        && isNearRelative(a.ForwardLimitAutosetPositionValue, b.ForwardLimitAutosetPositionValue)
        && isNearRelative(a.ReverseLimitAutosetPositionValue, b.ReverseLimitAutosetPositionValue)
        && a.ForwardLimitRemoteSensorID == b.ForwardLimitRemoteSensorID
        && a.ReverseLimitRemoteSensorID == b.ReverseLimitRemoteSensorID
        && a.ForwardLimitSource.value == b.ForwardLimitSource.value
        && a.ReverseLimitSource.value == b.ReverseLimitSource.value
        && a.ForwardLimitType.value == b.ForwardLimitType.value
        && a.ReverseLimitType.value == b.ReverseLimitType.value;
  }

  /**
   * Returns true if the two specified audio configurations are equal; otherwise, false.
   *
   * @param a first audio configuration to compare
   * @param b second audio configuration to compare
   * @return true if the two specified audio configurations are equal; otherwise, false
   */
  public static boolean isEqual(AudioConfigs a, AudioConfigs b) {
    return a.BeepOnBoot == b.BeepOnBoot;
  }

  /**
   * Returns true if the two specified software limit switch configurations are equal; otherwise,
   * false.
   *
   * @param a first software limit switch configuration to compare
   * @param b second software limit switch configuration to compare
   * @return true if the two specified software limit switch configurations are equal; otherwise,
   *     false
   */
  public static boolean isEqual(SoftwareLimitSwitchConfigs a, SoftwareLimitSwitchConfigs b) {
    return isNearRelative(a.ForwardSoftLimitThreshold, b.ForwardSoftLimitThreshold)
        && isNearRelative(a.ReverseSoftLimitThreshold, b.ReverseSoftLimitThreshold)
        && a.ReverseSoftLimitEnable == b.ReverseSoftLimitEnable
        && a.ForwardSoftLimitEnable == b.ForwardSoftLimitEnable;
  }

  /**
   * Returns true if the two specified motion magic configurations are equal; otherwise, false.
   *
   * @param a first motion magic configuration to compare
   * @param b second motion magic configuration to compare
   * @return true if the two specified motion magic configurations are equal; otherwise, false
   */
  public static boolean isEqual(MotionMagicConfigs a, MotionMagicConfigs b) {
    return isNearRelative(a.MotionMagicAcceleration, b.MotionMagicAcceleration)
        && isNearRelative(a.MotionMagicCruiseVelocity, b.MotionMagicCruiseVelocity)
        && isNearRelative(a.MotionMagicJerk, b.MotionMagicJerk)
        && isNearRelative(a.MotionMagicExpo_kV, b.MotionMagicExpo_kV)
        && isNearRelative(a.MotionMagicExpo_kA, b.MotionMagicExpo_kA);
  }

  /**
   * Returns true if the two values differ by at most RELATIVE_TOLERANCE of the larger one's size.
   */
  private static boolean isNearRelative(double a, double b) {
    return Math.abs(a - b) <= RELATIVE_TOLERANCE * Math.max(Math.abs(a), Math.abs(b));
  }

  private TalonFXConfigEquality() {}
}
