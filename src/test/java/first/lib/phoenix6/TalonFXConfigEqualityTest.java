package first.lib.phoenix6;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import java.util.function.Consumer;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

/**
 * Tests that verifying a TalonFX's configuration catches a mistake in any field that an IO class
 * sets, while tolerating how the TalonFX rounds what it stores. PhoenixConfigReadbackTest checks
 * the tolerances against values read back from a simulated TalonFX.
 */
class TalonFXConfigEqualityTest {

  /** A configuration like the arm's: gravity compensation, Motion Magic, and a fused CANcoder. */
  private static TalonFXConfiguration armConfig() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0.kP = 50.0;
    config.Slot0.kI = 0.0;
    config.Slot0.kD = 0.5;
    config.Slot0.kS = 0.10;
    config.Slot0.kV = 0.12;
    config.Slot0.kA = 0.01;
    config.Slot0.kG = 0.30;
    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.CurrentLimits.StatorCurrentLimit = 40.0;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 30.0;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLowerLimit = 20.0;
    config.CurrentLimits.SupplyCurrentLowerTime = 1.0;
    config.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    config.Feedback.FeedbackRemoteSensorID = 20;
    config.Feedback.SensorToMechanismRatio = 1.0;
    config.Feedback.RotorToSensorRatio = 81.0;
    config.TorqueCurrent.PeakForwardTorqueCurrent = 80.0;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -80.0;
    config.HardwareLimitSwitch.ReverseLimitEnable = true;
    config.HardwareLimitSwitch.ReverseLimitAutosetPositionEnable = true;
    config.HardwareLimitSwitch.ReverseLimitAutosetPositionValue = 0.0;
    config.MotionMagic.MotionMagicCruiseVelocity = 1.5;
    config.MotionMagic.MotionMagicExpo_kV = 0.12;
    config.MotionMagic.MotionMagicExpo_kA = 0.1;
    return config;
  }

  /** A small but meaningful change to one field that an IO class sets. */
  private record Change(String description, Consumer<TalonFXConfiguration> apply) {
    @Override
    public String toString() {
      return description;
    }
  }

  private static Stream<Change> changesThatMatter() {
    return Stream.of(
        new Change("kP 50 -> 50.1", c -> c.Slot0.kP = 50.1),
        new Change("kI 0 -> 0.01", c -> c.Slot0.kI = 0.01),
        new Change("kD 0.5 -> 0.51", c -> c.Slot0.kD = 0.51),
        new Change("kS 0.10 -> 0.11 V", c -> c.Slot0.kS = 0.11),
        new Change("kV 0.12 -> 0.121", c -> c.Slot0.kV = 0.121),
        new Change("kA 0.01 -> 0.011", c -> c.Slot0.kA = 0.011),
        new Change("kG 0.30 -> 0.31 V", c -> c.Slot0.kG = 0.31),
        new Change("gravity type", c -> c.Slot0.GravityType = GravityTypeValue.Elevator_Static),
        new Change(
            "inverted", c -> c.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive),
        new Change("neutral mode", c -> c.MotorOutput.NeutralMode = NeutralModeValue.Coast),
        new Change("stator limit 40 -> 40.5 A", c -> c.CurrentLimits.StatorCurrentLimit = 40.5),
        new Change("stator limit off", c -> c.CurrentLimits.StatorCurrentLimitEnable = false),
        new Change("supply limit 30 -> 30.5 A", c -> c.CurrentLimits.SupplyCurrentLimit = 30.5),
        new Change("supply limit off", c -> c.CurrentLimits.SupplyCurrentLimitEnable = false),
        new Change(
            "supply lower limit 20 -> 22 A", c -> c.CurrentLimits.SupplyCurrentLowerLimit = 22.0),
        new Change(
            "supply lower time 1.0 -> 1.1 s", c -> c.CurrentLimits.SupplyCurrentLowerTime = 1.1),
        new Change(
            "feedback source",
            c -> c.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder),
        new Change("remote sensor ID 20 -> 21", c -> c.Feedback.FeedbackRemoteSensorID = 21),
        new Change(
            "sensor-to-mechanism ratio 1 -> 1.001", c -> c.Feedback.SensorToMechanismRatio = 1.001),
        new Change("rotor-to-sensor ratio 81 -> 81.01", c -> c.Feedback.RotorToSensorRatio = 81.01),
        new Change(
            "peak forward torque 80 -> 80.5 A",
            c -> c.TorqueCurrent.PeakForwardTorqueCurrent = 80.5),
        new Change(
            "peak reverse torque -80 -> -80.5 A",
            c -> c.TorqueCurrent.PeakReverseTorqueCurrent = -80.5),
        new Change("reverse limit off", c -> c.HardwareLimitSwitch.ReverseLimitEnable = false),
        new Change(
            "reverse limit autoset off",
            c -> c.HardwareLimitSwitch.ReverseLimitAutosetPositionEnable = false),
        new Change(
            "reverse limit autoset position 0 -> 0.01",
            c -> c.HardwareLimitSwitch.ReverseLimitAutosetPositionValue = 0.01),
        new Change(
            "cruise velocity 1.5 -> 1.51", c -> c.MotionMagic.MotionMagicCruiseVelocity = 1.51),
        new Change("expo kV 0.12 -> 0.121", c -> c.MotionMagic.MotionMagicExpo_kV = 0.121),
        new Change("expo kA 0.1 -> 0.101", c -> c.MotionMagic.MotionMagicExpo_kA = 0.101));
  }

  @Test
  void identicalConfigurationsAreEqual() {
    assertTrue(TalonFXConfigEquality.isEqual(armConfig(), armConfig()));
  }

  @ParameterizedTest
  @MethodSource("changesThatMatter")
  void aChangeToAnyFieldAnIOClassSetsIsCaught(Change change) {
    TalonFXConfiguration changed = armConfig();
    change.apply().accept(changed);

    assertFalse(TalonFXConfigEquality.isEqual(armConfig(), changed));
  }

  @Test
  void valuesAsTheTalonFXStoresThemAreEqual() {
    // what Phoenix's simulated TalonFX read back for each value applied
    TalonFXConfiguration applied = new TalonFXConfiguration();
    applied.Slot0.kP = 12.345678;
    applied.Slot0.kS = 0.1234567;
    applied.Slot0.kG = 0.3456789;
    applied.CurrentLimits.StatorCurrentLimit = 87.654;
    applied.CurrentLimits.SupplyCurrentLowerLimit = 31.234;
    applied.CurrentLimits.SupplyCurrentLowerTime = 0.987;

    TalonFXConfiguration readBack = new TalonFXConfiguration();
    readBack.Slot0.kP = 12.34570026397705;
    readBack.Slot0.kS = 0.123046875;
    readBack.Slot0.kG = 0.345703125;
    readBack.CurrentLimits.StatorCurrentLimit = 87.69999694824219;
    readBack.CurrentLimits.SupplyCurrentLowerLimit = 31.0;
    readBack.CurrentLimits.SupplyCurrentLowerTime = 0.9800000190734863;

    assertTrue(TalonFXConfigEquality.isEqual(applied, readBack));
  }
}
