package first.robot.configs;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.lib.RobotConfig;
import first.lib.RobotConfig.CameraConfig;
import first.lib.RobotConfig.DRIVETRAIN_TYPE;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;
import java.util.stream.Collectors;
import java.util.stream.IntStream;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Named;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Translation3d;

/**
 * Checks every robot's config for mistakes that are easy to make when editing one by hand, such as
 * two motors with the same CAN ID or a steer offset in degrees instead of rotations.
 */
class RobotConfigTest {
  // the highest that a camera is expected to be mounted
  private static final double MAX_CAMERA_HEIGHT_METERS = 1.5;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
  }

  /**
   * Returns every robot's config. A new config must be added here; refer to everyConfigIsTested.
   */
  static Stream<Named<RobotConfig>> configs() {
    return Stream.of(
            new DefaultRobotConfig(),
            new NewPracticeRobotConfig(),
            new SavannaRobotConfig(),
            new PracticeBoardConfig(),
            new NorthstarTestPlatformConfig(),
            new XRPRobotConfig())
        .map(config -> Named.of(config.getClass().getSimpleName(), config));
  }

  @Test
  void everyConfigIsTested() throws IOException {
    Set<String> tested =
        configs()
            .map(config -> config.getPayload().getClass().getSimpleName())
            .collect(Collectors.toSet());

    Set<String> all;
    try (Stream<Path> files = Files.list(Path.of("src/main/java/first/robot/configs"))) {
      all =
          files
              .map(file -> file.getFileName().toString())
              .filter(name -> name.endsWith("Config.java"))
              .map(name -> name.substring(0, name.length() - ".java".length()))
              .collect(Collectors.toSet());
    }

    assertEquals(all, tested);
  }

  @ParameterizedTest
  @MethodSource("configs")
  void eachSwerveModuleHasAllOfItsSettings(RobotConfig config) {
    int modules = config.getSwerveDriveMotorCANIDs().length;

    // four modules, or none for a robot without a swerve drivetrain
    assertTrue(modules == 4 || modules == 0, "number of modules: " + modules);
    assertEquals(modules, config.getSwerveSteerMotorCANIDs().length, "steer motors");
    assertEquals(modules, config.getSwerveSteerEncoderCANIDs().length, "steer encoders");
    assertEquals(modules, config.getSwerveSteerOffsetsRots().length, "steer offsets");
  }

  @ParameterizedTest
  @MethodSource("configs")
  void noTwoDevicesOfTheSameTypeShareACanId(RobotConfig config) {
    // a motor and a CANcoder can have the same ID, but two motors (or two CANcoders) can't
    int[] motors =
        IntStream.concat(
                Arrays.stream(config.getSwerveDriveMotorCANIDs()),
                Arrays.stream(config.getSwerveSteerMotorCANIDs()))
            .toArray();
    assertAllDifferent(motors, "motor");
    assertAllDifferent(config.getSwerveSteerEncoderCANIDs(), "steer encoder");
  }

  @ParameterizedTest
  @MethodSource("configs")
  void steerOffsetsAreInRotations(RobotConfig config) {
    for (double offset : config.getSwerveSteerOffsetsRots()) {
      assertTrue(Math.abs(offset) <= 1.0, offset + " is more than a rotation; is it in degrees?");
    }
  }

  @ParameterizedTest
  @MethodSource("configs")
  void theDrivetrainsDimensionsArePlausible(RobotConfig config) {
    boolean hasDrivetrain =
        config.getSwerveDriveMotorCANIDs().length > 0
            || config.getDrivetrainType() == DRIVETRAIN_TYPE.DIFFERENTIAL;
    if (!hasDrivetrain) {
      return;
    }

    assertBetween(0.1, 1.0, config.getTrackwidthMeters(), "trackwidth (m)");
    assertBetween(0.1, 1.0, config.getWheelbaseMeters(), "wheelbase (m)");
    assertBetween(0.01, 0.1, config.getWheelRadiusMeters(), "wheel radius (m)");
    assertBetween(0.1, 7.0, config.getRobotMaxVelocityMPS(), "max velocity (m/s)");

    // the bumpers surround the wheels: the width is across the robot, like the trackwidth, and the
    // length is along it, like the wheelbase
    assertTrue(
        config.getRobotWidthWithBumpersMeters() > config.getTrackwidthMeters(),
        "the robot is narrower with bumpers than its trackwidth; are width and length swapped?");
    assertTrue(
        config.getRobotLengthWithBumpersMeters() > config.getWheelbaseMeters(),
        "the robot is shorter with bumpers than its wheelbase; are width and length swapped?");
  }

  @ParameterizedTest
  @MethodSource("configs")
  void theSpeedLimitsArePositive(RobotConfig config) {
    // every robot builds the drive-to-pose command's motion profiles from these, and a motion
    // profile's limits must be positive; the drivetrain limits its acceleration with them too. The
    // defaults are derived from the max velocity, trackwidth and wheelbase, so a config that leaves
    // those at zero gets limits of zero, or NaN.
    assertPositive(config.getRobotMaxVelocityMPS(), "max velocity (m/s)");
    assertPositive(
        config.getRobotMaxAccelerationWhenLimitedMPSPS(), "max acceleration when limited (m/s^2)");
    assertPositive(config.getRobotMaxAngularVelocityRPS(), "max angular velocity (rad/s)");
    assertPositive(
        config.getRobotMaxAngularAccelerationWhenLimitedRPSPS(),
        "max angular acceleration when limited (rad/s^2)");
    assertPositive(
        config.getDriveToPoseDriveMaxVelocityMPS(), "drive-to-pose max drive velocity (m/s)");
    assertPositive(
        config.getDriveToPoseDriveMaxAccelerationMPSPS(),
        "drive-to-pose max drive acceleration (m/s^2)");
    assertPositive(
        config.getDriveToPoseTurnMaxVelocityRPS(), "drive-to-pose max turn velocity (rad/s)");
    assertPositive(
        config.getDriveToPoseTurnMaxAccelerationRPSPS(),
        "drive-to-pose max turn acceleration (rad/s^2)");
  }

  @ParameterizedTest
  @MethodSource("configs")
  void eachCameraHasItsOwnLocationAndId(RobotConfig config) {
    // the location names the camera's logged values, and the ID selects the camera on the
    // coprocessor
    CameraConfig[] cameras = config.getCameraConfigs();
    assertEquals(
        cameras.length,
        Arrays.stream(cameras).map(CameraConfig::location).distinct().count(),
        "camera locations");
    assertEquals(
        cameras.length,
        Arrays.stream(cameras).map(CameraConfig::id).distinct().count(),
        "camera IDs");
  }

  @ParameterizedTest
  @MethodSource("configs")
  void everyCameraIsMountedOnTheRobot(RobotConfig config) {
    double halfLength = config.getRobotLengthWithBumpersMeters() / 2.0;
    double halfWidth = config.getRobotWidthWithBumpersMeters() / 2.0;

    for (CameraConfig camera : config.getCameraConfigs()) {
      Translation3d position = camera.robotToCameraTransform().getTranslation();
      String name = "camera " + camera.location();

      assertBetween(0.0, MAX_CAMERA_HEIGHT_METERS, position.getZ(), name + " height (m)");
      // a config without the robot's dimensions treats it as a point; so, only its height is
      // checked
      if (halfLength > 0.0 && halfWidth > 0.0) {
        assertBetween(-halfLength, halfLength, position.getX(), name + " x (m)");
        assertBetween(-halfWidth, halfWidth, position.getY(), name + " y (m)");
      }
    }
  }

  private static void assertAllDifferent(int[] ids, String device) {
    Set<Integer> seen = new HashSet<>();
    for (int id : ids) {
      assertTrue(seen.add(id), "two " + device + "s have the CAN ID " + id);
    }
  }

  private static void assertPositive(double actual, String what) {
    assertTrue(actual > 0.0 && Double.isFinite(actual), what + " is " + actual);
  }

  private static void assertBetween(double min, double max, double actual, String what) {
    assertTrue(min <= actual && actual <= max, what + " is " + actual);
  }
}
