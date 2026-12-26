package first.lib.gyro;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import first.lib.gyro.GyroIO.GyroIOInputs;
import first.lib.phoenix6.Phoenix6Util;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/**
 * Tests GyroIOPigeon2 with Phoenix's simulated Pigeon 2, as a second Pigeon mounted on a mechanism:
 * that it applies its configuration (in particular, its mount pose), and that its simulated state
 * can be set from the mechanism's simulation. (Each test's Pigeon has its own label, since WPILib
 * allows each of the alerts that a Pigeon creates to be created only once.)
 */
class GyroIOPigeon2Test {
  private static final CANBus BUS = new CANBus("");

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
  }

  /** Refreshes the signals and updates the inputs until the condition holds or 2 s pass. */
  private static void updateUntil(GyroIOPigeon2 io, GyroIOInputs inputs, BooleanSupplier condition)
      throws InterruptedException {
    for (int i = 0; i < 100; i++) {
      Phoenix6Util.refreshAll();
      io.updateInputs(inputs);
      if (condition.getAsBoolean()) {
        return;
      }
      Thread.sleep(20);
    }
  }

  @Test
  void itsConfigurationIsApplied() {
    Pigeon2Configuration config = new Pigeon2Configuration();
    config.MountPose.MountPoseRoll = -90.0;
    config.MountPose.MountPoseYaw = 90.0;
    new GyroIOPigeon2(21, BUS, config, "Arm", "Pigeon 21");

    // read the configuration back from the simulated device
    Pigeon2Configuration readBack = new Pigeon2Configuration();
    try (Pigeon2 readBackPigeon = new Pigeon2(21, BUS)) {
      readBackPigeon.getConfigurator().refresh(readBack);
    }
    assertEquals(-90.0, readBack.MountPose.MountPoseRoll, 0.001);
    assertEquals(90.0, readBack.MountPose.MountPoseYaw, 0.001);
  }

  @Test
  void itReportsTheSimulatedState() throws InterruptedException {
    GyroIOPigeon2 io = new GyroIOPigeon2(22, BUS, new Pigeon2Configuration(), "Arm", "Pigeon 22");
    io.setSimulatedStateSource(
        () -> new GyroIOPigeon2.SimulatedState(30.0, 10.0, -20.0, 0.0, 0.0, 0.0));
    GyroIOInputs inputs = new GyroIOInputs();

    updateUntil(io, inputs, () -> Math.abs(inputs.pitch.in(Degrees) - 10.0) < 0.1);

    assertEquals(30.0, inputs.yaw.in(Degrees), 0.1);
    assertEquals(10.0, inputs.pitch.in(Degrees), 0.1);
    assertEquals(-20.0, inputs.roll.in(Degrees), 0.1);
  }

  @Test
  void itReportsTheSimulatedAngularVelocities() throws InterruptedException {
    GyroIOPigeon2 io = new GyroIOPigeon2(23, BUS, new Pigeon2Configuration(), "Arm", "Pigeon 23");
    io.setSimulatedStateSource(
        () -> new GyroIOPigeon2.SimulatedState(0.0, 0.0, 0.0, 45.0, -15.0, 5.0));
    GyroIOInputs inputs = new GyroIOInputs();

    updateUntil(io, inputs, () -> Math.abs(inputs.yawVelocity.in(DegreesPerSecond) - 45.0) < 0.1);

    assertEquals(45.0, inputs.yawVelocity.in(DegreesPerSecond), 0.1);
    assertEquals(-15.0, inputs.pitchVelocity.in(DegreesPerSecond), 0.1);
    assertEquals(5.0, inputs.rollVelocity.in(DegreesPerSecond), 0.1);
  }
}
