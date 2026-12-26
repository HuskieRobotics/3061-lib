package first.lib.phoenix6;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import java.util.List;
import java.util.Random;
import java.util.function.BiConsumer;
import java.util.function.Function;
import java.util.function.Supplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.util.Alert;

/**
 * Applies configurations to Phoenix's simulated TalonFX, CANcoder, CANrange, and Pigeon 2 with
 * Phoenix6Util.applyAndCheckConfiguration, which reads each configuration back and compares it with
 * the one applied. Every field that the comparisons check is set to a value that the device has to
 * round, so these tests fail if a comparison's tolerance is tighter than how precisely the device
 * stores the field. (The equality tests check that each tolerance is loose enough to catch a
 * mistake.) This assumes that the simulated devices round values as the real ones do; on the robot,
 * a configuration that fails verification raises an alert at boot.
 */
class PhoenixConfigReadbackTest {

  private static final int CONFIGURATIONS_PER_DEVICE = 3;

  private static TalonFX talonFX;
  private static CANcoder canCoder;
  private static CANrange canRange;
  private static Pigeon2 pigeon;

  // WPILib allows each alert to be created only once; so, the tests share one
  private static final Alert configAlert =
      new Alert("PhoenixConfigReadbackTest", "configuration failed", Alert.Level.HIGH);

  /**
   * A configuration field, and the range of valid values to which it's set.
   *
   * @param <C> the configuration's type
   */
  private record Field<C>(
      String name, double min, double max, BiConsumer<C, Double> set, Function<C, Double> get) {}

  private static final List<Field<TalonFXConfiguration>> TALON_FX_FIELDS =
      List.of(
          new Field<>("Slot0.kP", 0, 100, (c, v) -> c.Slot0.kP = v, c -> c.Slot0.kP),
          new Field<>("Slot0.kI", 0, 10, (c, v) -> c.Slot0.kI = v, c -> c.Slot0.kI),
          new Field<>("Slot0.kD", 0, 10, (c, v) -> c.Slot0.kD = v, c -> c.Slot0.kD),
          new Field<>("Slot0.kS", -1, 1, (c, v) -> c.Slot0.kS = v, c -> c.Slot0.kS),
          new Field<>("Slot0.kV", 0, 2, (c, v) -> c.Slot0.kV = v, c -> c.Slot0.kV),
          new Field<>("Slot0.kA", 0, 1, (c, v) -> c.Slot0.kA = v, c -> c.Slot0.kA),
          new Field<>("Slot0.kG", -2, 2, (c, v) -> c.Slot0.kG = v, c -> c.Slot0.kG),
          new Field<>("Slot1.kS", -1, 1, (c, v) -> c.Slot1.kS = v, c -> c.Slot1.kS),
          new Field<>("Slot2.kG", -2, 2, (c, v) -> c.Slot2.kG = v, c -> c.Slot2.kG),
          new Field<>(
              "MotorOutput.DutyCycleNeutralDeadband",
              0,
              0.25,
              (c, v) -> c.MotorOutput.DutyCycleNeutralDeadband = v,
              c -> c.MotorOutput.DutyCycleNeutralDeadband),
          new Field<>(
              "MotorOutput.PeakForwardDutyCycle",
              0,
              1,
              (c, v) -> c.MotorOutput.PeakForwardDutyCycle = v,
              c -> c.MotorOutput.PeakForwardDutyCycle),
          new Field<>(
              "MotorOutput.PeakReverseDutyCycle",
              -1,
              0,
              (c, v) -> c.MotorOutput.PeakReverseDutyCycle = v,
              c -> c.MotorOutput.PeakReverseDutyCycle),
          new Field<>(
              "CurrentLimits.StatorCurrentLimit",
              1,
              200,
              (c, v) -> c.CurrentLimits.StatorCurrentLimit = v,
              c -> c.CurrentLimits.StatorCurrentLimit),
          new Field<>(
              "CurrentLimits.SupplyCurrentLimit",
              1,
              100,
              (c, v) -> c.CurrentLimits.SupplyCurrentLimit = v,
              c -> c.CurrentLimits.SupplyCurrentLimit),
          new Field<>(
              "CurrentLimits.SupplyCurrentLowerLimit",
              1,
              70,
              (c, v) -> c.CurrentLimits.SupplyCurrentLowerLimit = v,
              c -> c.CurrentLimits.SupplyCurrentLowerLimit),
          new Field<>(
              "CurrentLimits.SupplyCurrentLowerTime",
              0,
              2.5,
              (c, v) -> c.CurrentLimits.SupplyCurrentLowerTime = v,
              c -> c.CurrentLimits.SupplyCurrentLowerTime),
          new Field<>(
              "Voltage.SupplyVoltageTimeConstant",
              0,
              0.1,
              (c, v) -> c.Voltage.SupplyVoltageTimeConstant = v,
              c -> c.Voltage.SupplyVoltageTimeConstant),
          new Field<>(
              "Voltage.PeakForwardVoltage",
              0,
              16,
              (c, v) -> c.Voltage.PeakForwardVoltage = v,
              c -> c.Voltage.PeakForwardVoltage),
          new Field<>(
              "Voltage.PeakReverseVoltage",
              -16,
              0,
              (c, v) -> c.Voltage.PeakReverseVoltage = v,
              c -> c.Voltage.PeakReverseVoltage),
          new Field<>(
              "TorqueCurrent.PeakForwardTorqueCurrent",
              0,
              800,
              (c, v) -> c.TorqueCurrent.PeakForwardTorqueCurrent = v,
              c -> c.TorqueCurrent.PeakForwardTorqueCurrent),
          new Field<>(
              "TorqueCurrent.PeakReverseTorqueCurrent",
              -800,
              0,
              (c, v) -> c.TorqueCurrent.PeakReverseTorqueCurrent = v,
              c -> c.TorqueCurrent.PeakReverseTorqueCurrent),
          // Phoenix documents a maximum of 25 A, but the simulated TalonFX wraps values above
          // 2.55 A (e.g., 3 A is read back as 0.44 A), which verification rightly reports
          new Field<>(
              "TorqueCurrent.TorqueNeutralDeadband",
              0,
              2.5,
              (c, v) -> c.TorqueCurrent.TorqueNeutralDeadband = v,
              c -> c.TorqueCurrent.TorqueNeutralDeadband),
          new Field<>(
              "Feedback.FeedbackRotorOffset",
              -1,
              1,
              (c, v) -> c.Feedback.FeedbackRotorOffset = v,
              c -> c.Feedback.FeedbackRotorOffset),
          new Field<>(
              "Feedback.SensorToMechanismRatio",
              0.1,
              200,
              (c, v) -> c.Feedback.SensorToMechanismRatio = v,
              c -> c.Feedback.SensorToMechanismRatio),
          new Field<>(
              "Feedback.RotorToSensorRatio",
              0.1,
              200,
              (c, v) -> c.Feedback.RotorToSensorRatio = v,
              c -> c.Feedback.RotorToSensorRatio),
          new Field<>(
              "OpenLoopRamps.DutyCycleOpenLoopRampPeriod",
              0,
              1,
              (c, v) -> c.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = v,
              c -> c.OpenLoopRamps.DutyCycleOpenLoopRampPeriod),
          new Field<>(
              "OpenLoopRamps.VoltageOpenLoopRampPeriod",
              0,
              1,
              (c, v) -> c.OpenLoopRamps.VoltageOpenLoopRampPeriod = v,
              c -> c.OpenLoopRamps.VoltageOpenLoopRampPeriod),
          new Field<>(
              "OpenLoopRamps.TorqueOpenLoopRampPeriod",
              0,
              10,
              (c, v) -> c.OpenLoopRamps.TorqueOpenLoopRampPeriod = v,
              c -> c.OpenLoopRamps.TorqueOpenLoopRampPeriod),
          new Field<>(
              "ClosedLoopRamps.DutyCycleClosedLoopRampPeriod",
              0,
              1,
              (c, v) -> c.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = v,
              c -> c.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod),
          new Field<>(
              "ClosedLoopRamps.VoltageClosedLoopRampPeriod",
              0,
              1,
              (c, v) -> c.ClosedLoopRamps.VoltageClosedLoopRampPeriod = v,
              c -> c.ClosedLoopRamps.VoltageClosedLoopRampPeriod),
          new Field<>(
              "ClosedLoopRamps.TorqueClosedLoopRampPeriod",
              0,
              10,
              (c, v) -> c.ClosedLoopRamps.TorqueClosedLoopRampPeriod = v,
              c -> c.ClosedLoopRamps.TorqueClosedLoopRampPeriod),
          new Field<>(
              "HardwareLimitSwitch.ForwardLimitAutosetPositionValue",
              -100,
              100,
              (c, v) -> c.HardwareLimitSwitch.ForwardLimitAutosetPositionValue = v,
              c -> c.HardwareLimitSwitch.ForwardLimitAutosetPositionValue),
          new Field<>(
              "HardwareLimitSwitch.ReverseLimitAutosetPositionValue",
              -100,
              100,
              (c, v) -> c.HardwareLimitSwitch.ReverseLimitAutosetPositionValue = v,
              c -> c.HardwareLimitSwitch.ReverseLimitAutosetPositionValue),
          new Field<>(
              "SoftwareLimitSwitch.ForwardSoftLimitThreshold",
              -100,
              100,
              (c, v) -> c.SoftwareLimitSwitch.ForwardSoftLimitThreshold = v,
              c -> c.SoftwareLimitSwitch.ForwardSoftLimitThreshold),
          new Field<>(
              "SoftwareLimitSwitch.ReverseSoftLimitThreshold",
              -100,
              100,
              (c, v) -> c.SoftwareLimitSwitch.ReverseSoftLimitThreshold = v,
              c -> c.SoftwareLimitSwitch.ReverseSoftLimitThreshold),
          new Field<>(
              "MotionMagic.MotionMagicCruiseVelocity",
              0,
              100,
              (c, v) -> c.MotionMagic.MotionMagicCruiseVelocity = v,
              c -> c.MotionMagic.MotionMagicCruiseVelocity),
          new Field<>(
              "MotionMagic.MotionMagicAcceleration",
              0,
              500,
              (c, v) -> c.MotionMagic.MotionMagicAcceleration = v,
              c -> c.MotionMagic.MotionMagicAcceleration),
          new Field<>(
              "MotionMagic.MotionMagicJerk",
              0,
              5000,
              (c, v) -> c.MotionMagic.MotionMagicJerk = v,
              c -> c.MotionMagic.MotionMagicJerk),
          new Field<>(
              "MotionMagic.MotionMagicExpo_kV",
              0.001,
              2,
              (c, v) -> c.MotionMagic.MotionMagicExpo_kV = v,
              c -> c.MotionMagic.MotionMagicExpo_kV),
          new Field<>(
              "MotionMagic.MotionMagicExpo_kA",
              0.00001,
              1,
              (c, v) -> c.MotionMagic.MotionMagicExpo_kA = v,
              c -> c.MotionMagic.MotionMagicExpo_kA));

  private static final List<Field<CANcoderConfiguration>> CANCODER_FIELDS =
      List.of(
          new Field<>(
              "MagnetSensor.MagnetOffset",
              -1,
              1,
              (c, v) -> c.MagnetSensor.MagnetOffset = v,
              c -> c.MagnetSensor.MagnetOffset),
          new Field<>(
              "MagnetSensor.AbsoluteSensorDiscontinuityPoint",
              0,
              1,
              (c, v) -> c.MagnetSensor.AbsoluteSensorDiscontinuityPoint = v,
              c -> c.MagnetSensor.AbsoluteSensorDiscontinuityPoint));

  private static final List<Field<CANrangeConfiguration>> CANRANGE_FIELDS =
      List.of(
          new Field<>(
              "FovParams.FOVCenterX",
              -11.8,
              11.8,
              (c, v) -> c.FovParams.FOVCenterX = v,
              c -> c.FovParams.FOVCenterX),
          new Field<>(
              "FovParams.FOVCenterY",
              -11.8,
              11.8,
              (c, v) -> c.FovParams.FOVCenterY = v,
              c -> c.FovParams.FOVCenterY),
          new Field<>(
              "FovParams.FOVRangeX",
              6.75,
              27,
              (c, v) -> c.FovParams.FOVRangeX = v,
              c -> c.FovParams.FOVRangeX),
          new Field<>(
              "FovParams.FOVRangeY",
              6.75,
              27,
              (c, v) -> c.FovParams.FOVRangeY = v,
              c -> c.FovParams.FOVRangeY),
          new Field<>(
              "ProximityParams.MinSignalStrengthForValidMeasurement",
              1,
              15000,
              (c, v) -> c.ProximityParams.MinSignalStrengthForValidMeasurement = v,
              c -> c.ProximityParams.MinSignalStrengthForValidMeasurement),
          new Field<>(
              "ProximityParams.ProximityHysteresis",
              0,
              1,
              (c, v) -> c.ProximityParams.ProximityHysteresis = v,
              c -> c.ProximityParams.ProximityHysteresis),
          new Field<>(
              "ProximityParams.ProximityThreshold",
              0,
              4,
              (c, v) -> c.ProximityParams.ProximityThreshold = v,
              c -> c.ProximityParams.ProximityThreshold),
          new Field<>(
              "ToFParams.UpdateFrequency",
              5,
              50,
              (c, v) -> c.ToFParams.UpdateFrequency = v,
              c -> c.ToFParams.UpdateFrequency));

  private static final List<Field<Pigeon2Configuration>> PIGEON2_FIELDS =
      List.of(
          new Field<>(
              "MountPose.MountPoseYaw",
              -360,
              360,
              (c, v) -> c.MountPose.MountPoseYaw = v,
              c -> c.MountPose.MountPoseYaw),
          new Field<>(
              "MountPose.MountPosePitch",
              -360,
              360,
              (c, v) -> c.MountPose.MountPosePitch = v,
              c -> c.MountPose.MountPosePitch),
          new Field<>(
              "MountPose.MountPoseRoll",
              -360,
              360,
              (c, v) -> c.MountPose.MountPoseRoll = v,
              c -> c.MountPose.MountPoseRoll),
          new Field<>(
              "GyroTrim.GyroScalarX",
              -180,
              180,
              (c, v) -> c.GyroTrim.GyroScalarX = v,
              c -> c.GyroTrim.GyroScalarX),
          new Field<>(
              "GyroTrim.GyroScalarY",
              -180,
              180,
              (c, v) -> c.GyroTrim.GyroScalarY = v,
              c -> c.GyroTrim.GyroScalarY),
          new Field<>(
              "GyroTrim.GyroScalarZ",
              -180,
              180,
              (c, v) -> c.GyroTrim.GyroScalarZ = v,
              c -> c.GyroTrim.GyroScalarZ));

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    CANBus bus = new CANBus("");
    talonFX = new TalonFX(1, bus);
    canCoder = new CANcoder(2, bus);
    canRange = new CANrange(3, bus);
    pigeon = new Pigeon2(4, bus);
  }

  /** Returns a configuration with every field set to a random value in its range. */
  private static <C> C randomConfiguration(
      Supplier<C> create, List<Field<C>> fields, Random random) {
    C config = create.get();
    for (Field<C> field : fields) {
      field.set().accept(config, field.min() + random.nextDouble() * (field.max() - field.min()));
    }
    return config;
  }

  /** Describes the fields whose values were read back differently than they were applied. */
  private static <C> String describeDifferences(C applied, C readBack, List<Field<C>> fields) {
    StringBuilder differences = new StringBuilder("read back differently:");
    for (Field<C> field : fields) {
      double appliedValue = field.get().apply(applied);
      double readValue = field.get().apply(readBack);
      if (appliedValue != readValue) {
        differences.append(
            String.format("%n  %s: applied %s, read %s", field.name(), appliedValue, readValue));
      }
    }
    return differences.toString();
  }

  @Test
  void everyTalonFXFieldIsReadBackWithinItsTolerance() {
    Random random = new Random(3061);
    for (int i = 0; i < CONFIGURATIONS_PER_DEVICE; i++) {
      TalonFXConfiguration applied =
          randomConfiguration(TalonFXConfiguration::new, TALON_FX_FIELDS, random);
      boolean verified = Phoenix6Util.applyAndCheckConfiguration(talonFX, applied, configAlert);

      TalonFXConfiguration readBack = new TalonFXConfiguration();
      talonFX.getConfigurator().refresh(readBack);
      assertTrue(verified, describeDifferences(applied, readBack, TALON_FX_FIELDS));
    }
  }

  @Test
  void everyCANcoderFieldIsReadBackWithinItsTolerance() {
    Random random = new Random(3061);
    for (int i = 0; i < CONFIGURATIONS_PER_DEVICE; i++) {
      CANcoderConfiguration applied =
          randomConfiguration(CANcoderConfiguration::new, CANCODER_FIELDS, random);
      boolean verified = Phoenix6Util.applyAndCheckConfiguration(canCoder, applied, configAlert);

      CANcoderConfiguration readBack = new CANcoderConfiguration();
      canCoder.getConfigurator().refresh(readBack);
      assertTrue(verified, describeDifferences(applied, readBack, CANCODER_FIELDS));
    }
  }

  @Test
  void everyCANrangeFieldIsReadBackWithinItsTolerance() {
    Random random = new Random(3061);
    for (int i = 0; i < CONFIGURATIONS_PER_DEVICE; i++) {
      CANrangeConfiguration applied =
          randomConfiguration(CANrangeConfiguration::new, CANRANGE_FIELDS, random);
      boolean verified = Phoenix6Util.applyAndCheckConfiguration(canRange, applied, configAlert);

      CANrangeConfiguration readBack = new CANrangeConfiguration();
      canRange.getConfigurator().refresh(readBack);
      assertTrue(verified, describeDifferences(applied, readBack, CANRANGE_FIELDS));
    }
  }

  @Test
  void everyPigeon2FieldIsReadBackWithinItsTolerance() {
    Random random = new Random(3061);
    for (int i = 0; i < CONFIGURATIONS_PER_DEVICE; i++) {
      Pigeon2Configuration applied =
          randomConfiguration(Pigeon2Configuration::new, PIGEON2_FIELDS, random);
      boolean verified = Phoenix6Util.applyAndCheckConfiguration(pigeon, applied, configAlert);

      Pigeon2Configuration readBack = new Pigeon2Configuration();
      pigeon.getConfigurator().refresh(readBack);
      assertTrue(verified, describeDifferences(applied, readBack, PIGEON2_FIELDS));
    }
  }

  @Test
  void aConfigurationThatCannotBeAppliedRaisesTheAlert() {
    // the magnet offset must be within [-1, 1] rotations; so, this configuration can't be applied
    // as is, and every try fails
    CANcoderConfiguration invalid = new CANcoderConfiguration();
    invalid.MagnetSensor.MagnetOffset = 5.0;
    assertFalse(Phoenix6Util.applyAndCheckConfiguration(canCoder, invalid, configAlert));
    assertTrue(configAlert.get());
    assertEquals(
        "Failed to apply config for CANcoder [" + canCoder.getDeviceID() + "] after 5 attempts",
        configAlert.getText());
  }
}
