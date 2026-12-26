package first.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.lib.RobotConfig;
import first.lib.util.FieldConstants;
import first.lib.util.RobotOdometry;
import first.lib.vision.VisionIO.AprilTagVisionIOInputs;
import first.lib.vision.VisionIO.ObjDetectVisionIOInputs;
import first.lib.vision.VisionIO.PoseObservation;
import first.lib.vision.VisionIO.PoseObservationType;
import first.lib.vision.VisionIO.VisionIOInputs;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.TimestampedDoubleArray;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * Tests how VisionIONorthstar reads the frames that Northstar publishes. The frames are built by
 * hand from the layout documented in VisionIONorthstar.processAprilTagFrame, rather than by
 * VisionIONorthstarSim, so that a mistake shared by the simulator and the parser can't hide here.
 */
class VisionIONorthstarTest {
  private static final double EPSILON = 1e-6;

  // the camera is at the center of the robot, half a meter up, facing forward; so, the robot's
  // heading is the camera's yaw
  private static final Transform3d ROBOT_TO_CAMERA =
      new Transform3d(new Translation3d(0.0, 0.0, 0.5), new Rotation3d());

  // tags in the 2026 layout; tag 32 is the highest-numbered
  private static final int[] TAG_IDS = {25, 26, 32};
  // a tag ID that isn't in the layout
  private static final int UNKNOWN_TAG_ID = 40;

  private static final Pose3d CAMERA_POSE = new Pose3d(4.0, 3.0, 0.5, new Rotation3d(0, 0, 0.3));
  // the two solutions for a single tag: facing nearly along the field and facing nearly back
  private static final Pose3d SOLUTION_0 = new Pose3d(4.0, 3.0, 0.5, new Rotation3d(0, 0, 0.2));
  private static final Pose3d SOLUTION_1 = new Pose3d(4.2, 2.6, 0.5, new Rotation3d(0, 0, 2.5));

  private static final TestOdometry odometry = new TestOdometry();
  private static int cameraCount = 0;

  /** Supplies the robot's estimated heading, which is used to choose between single-tag poses. */
  private static class TestOdometry extends RobotOdometry {
    private Rotation2d heading = Rotation2d.ZERO;

    @Override
    public Pose2d getEstimatedPose() {
      return new Pose2d(0.0, 0.0, heading);
    }

    @Override
    protected void addVisionMeasurement(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs) {}

    @Override
    protected Optional<Pose2d> sampleAt(double timestampSeconds) {
      return Optional.empty();
    }
  }

  /** A Northstar camera whose frames and power metrics are supplied by the test. */
  private static class TestNorthstar extends VisionIONorthstar {
    private final List<TimestampedDoubleArray> frames = new ArrayList<>();
    private double[] powerMetrics = new double[] {};

    TestNorthstar() {
      super(
          FieldConstants.defaultAprilTagType,
          RobotConfig.CameraConfig.builder()
              .robotToCameraTransform(ROBOT_TO_CAMERA)
              .id("test")
              .location("Test" + cameraCount++)
              .width(1920)
              .height(1200)
              .stdDevFactor(1.0)
              .build());
    }

    /**
     * Publishes a frame captured at the specified time, in seconds. NetworkTables timestamps are in
     * nanoseconds. (The factor is written out rather than taken from VisionIONorthstar, so that a
     * mistake in VisionIONorthstar's constant isn't repeated here.)
     */
    void publish(double timestampSecs, double[] values) {
      long timestampNanos = Math.round(timestampSecs * 1e9);
      frames.add(new TimestampedDoubleArray(timestampNanos, timestampNanos, values));
    }

    @Override
    protected void startTimeSyncServer() {}

    @Override
    protected boolean isConnected() {
      return true;
    }

    @Override
    protected boolean isTimeSynced() {
      return true;
    }

    @Override
    protected TimestampedDoubleArray[] readAprilTagFrames() {
      TimestampedDoubleArray[] queue = frames.toArray(new TimestampedDoubleArray[0]);
      frames.clear();
      return queue;
    }

    @Override
    protected double[] getPowerMetrics() {
      return powerMetrics;
    }
  }

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    RobotOdometry.setInstance(odometry);
    SimHooks.pauseTiming();
    RobotState.observeUserProgramStarting();
  }

  @Test
  void frameTimestampsInNanosecondsBecomeSeconds() {
    TestNorthstar camera = new TestNorthstar();
    double captureTime = Timer.getTimestamp() - 0.025;
    camera.publish(captureTime, multiTagFrame(CAMERA_POSE, 0.4, TAG_IDS));

    PoseObservation observation = onlyObservation(camera);

    assertEquals(captureTime, observation.timestamp(), EPSILON);
    assertEquals(0.025, observation.latencySecs(), EPSILON);
  }

  @Test
  void aMultiTagFrameIsAMultiTagObservation() {
    TestNorthstar camera = new TestNorthstar();
    camera.publish(Timer.getTimestamp(), multiTagFrame(CAMERA_POSE, 0.4, TAG_IDS));

    PoseObservation observation = onlyObservation(camera);

    assertEquals(PoseObservationType.MULTI_TAG, observation.type());
    assertPosesEqual(CAMERA_POSE, observation.cameraPose());
    assertEquals(0.4, observation.reprojectionError(), EPSILON);
    assertEquals(0.0, observation.averageAmbiguity(), EPSILON);
    assertEquals(TAG_IDS.length, observation.numTags());
    assertEquals(averageDistance(CAMERA_POSE, TAG_IDS), observation.averageTagDistance(), EPSILON);
  }

  @Test
  void everyTagSeenIsInTheBitmapIncludingTheHighestNumbered() {
    TestNorthstar camera = new TestNorthstar();
    camera.publish(Timer.getTimestamp(), multiTagFrame(CAMERA_POSE, 0.4, TAG_IDS));

    long bitmap = onlyObservation(camera).tagsSeenBitMap();

    long expected = 0;
    for (int id : TAG_IDS) {
      expected |= 1L << id;
    }
    assertEquals(expected, bitmap);
    assertEquals(32, FieldConstants.aprilTagCount, "32 is the highest-numbered tag");
  }

  @Test
  void whileEnabledASingleTagFrameUsesTheSolutionThatAgreesWithTheGyro() {
    setEnabled(true);
    TestNorthstar camera = new TestNorthstar();

    // the gyro agrees with the second solution, although the first fits the tag better
    odometry.heading = SOLUTION_1.getRotation().toRotation2d();
    camera.publish(Timer.getTimestamp(), singleTagFrame(SOLUTION_0, 0.1, SOLUTION_1, 0.3));

    PoseObservation observation = onlyObservation(camera);

    assertEquals(PoseObservationType.SINGLE_TAG, observation.type());
    assertPosesEqual(SOLUTION_1, observation.cameraPose());
    // the chosen solution's reprojection error is reported as its ambiguity
    assertEquals(0.3, observation.averageAmbiguity(), EPSILON);
    assertEquals(1, observation.numTags());
  }

  @Test
  void whileDisabledASingleTagFrameUsesTheSolutionThatFitsTheTagBetter() {
    setEnabled(false);
    TestNorthstar camera = new TestNorthstar();

    // the gyro is ignored while disabled, since the robot may have been moved by hand
    odometry.heading = SOLUTION_1.getRotation().toRotation2d();
    camera.publish(Timer.getTimestamp(), singleTagFrame(SOLUTION_0, 0.1, SOLUTION_1, 0.3));

    PoseObservation observation = onlyObservation(camera);

    assertPosesEqual(SOLUTION_0, observation.cameraPose());
    assertEquals(0.1, observation.averageAmbiguity(), EPSILON);
  }

  @Test
  void aSingleTagFrameWhoseSolutionsFitAboutEquallyWellIsDropped() {
    setEnabled(true);
    TestNorthstar camera = new TestNorthstar();

    // neither solution's error is less than SINGLE_TAG_SOLUTION_ERROR_RATIO times the other's
    double error0 = 0.2;
    double error1 = error0 / VisionConstants.SINGLE_TAG_SOLUTION_ERROR_RATIO - 0.01;
    camera.publish(Timer.getTimestamp(), singleTagFrame(SOLUTION_0, error0, SOLUTION_1, error1));

    assertEquals(0, update(camera).poseObservations.length);
  }

  @Test
  void framesWithoutATagInTheLayoutAreIgnored() {
    TestNorthstar camera = new TestNorthstar();
    double now = Timer.getTimestamp();
    camera.publish(now, new double[] {});
    camera.publish(now, new double[] {0});
    camera.publish(now, multiTagFrame(CAMERA_POSE, 0.4));
    camera.publish(now, multiTagFrame(CAMERA_POSE, 0.4, UNKNOWN_TAG_ID));

    VisionIOInputs inputs = update(camera);

    assertTrue(inputs.receivingFrames);
    assertEquals(0, inputs.poseObservations.length);
  }

  @Test
  void eachFrameReceivedSinceTheLastUpdateIsAnObservation() {
    TestNorthstar camera = new TestNorthstar();
    double now = Timer.getTimestamp();
    camera.publish(now - 0.02, multiTagFrame(CAMERA_POSE, 0.4, TAG_IDS));
    camera.publish(now - 0.01, multiTagFrame(CAMERA_POSE, 0.4, TAG_IDS));

    VisionIOInputs inputs = update(camera);
    assertEquals(2, inputs.poseObservations.length);

    // no frames have arrived since
    inputs = update(camera);
    assertFalse(inputs.receivingFrames);
    assertEquals(0, inputs.poseObservations.length);
  }

  @Test
  void thermalPressureCodesAreNamed() {
    TestNorthstar camera = new TestNorthstar();
    String[] names = {"Nominal", "Fair", "Serious", "Critical"};
    for (int code = 0; code < names.length; code++) {
      camera.powerMetrics = new double[] {1.5, 2.5, 3.5, code};
      assertEquals(names[code], update(camera).thermalPressure);
    }

    camera.powerMetrics = new double[] {1.5, 2.5, 3.5, 7};
    VisionIOInputs inputs = update(camera);
    assertEquals("Unknown", inputs.thermalPressure);
    assertEquals(1.5, inputs.cpuPower, EPSILON);
    assertEquals(2.5, inputs.gpuPower, EPSILON);
    assertEquals(3.5, inputs.anePower, EPSILON);
  }

  @Test
  void powerMetricsAreIgnoredUntilNorthstarPublishesThem() {
    TestNorthstar camera = new TestNorthstar();
    camera.powerMetrics = new double[] {};

    VisionIOInputs inputs = update(camera);

    assertEquals("", inputs.thermalPressure);
    assertEquals(0.0, inputs.cpuPower, EPSILON);
  }

  /**
   * Returns a frame in which multiple tags were seen: the number of camera poses (1), the
   * reprojection error, the camera's pose, the number of tags, and their IDs.
   */
  private static double[] multiTagFrame(Pose3d cameraPose, double error, int... tagIds) {
    List<Double> values = new ArrayList<>();
    values.add(1.0);
    values.add(error);
    addPose(values, cameraPose);
    addTagIds(values, tagIds);
    return toArray(values);
  }

  /**
   * Returns a frame in which a single tag was seen: the number of camera poses (2), the error and
   * pose of each of the two solutions, and the tag (the first of TAG_IDS).
   */
  private static double[] singleTagFrame(
      Pose3d solution0, double error0, Pose3d solution1, double error1) {
    List<Double> values = new ArrayList<>();
    values.add(2.0);
    values.add(error0);
    addPose(values, solution0);
    values.add(error1);
    addPose(values, solution1);
    addTagIds(values, TAG_IDS[0]);
    return toArray(values);
  }

  /** Adds a pose as x, y, z, qw, qx, qy, qz. */
  private static void addPose(List<Double> values, Pose3d pose) {
    Quaternion q = pose.getRotation().getQuaternion();
    values.addAll(
        List.of(pose.getX(), pose.getY(), pose.getZ(), q.getW(), q.getX(), q.getY(), q.getZ()));
  }

  /**
   * Adds the number of tags and their IDs. Northstar follows these with each tag's corners and
   * distance, which VisionIONorthstar doesn't read.
   */
  private static void addTagIds(List<Double> values, int... tagIds) {
    values.add((double) tagIds.length);
    for (int id : tagIds) {
      values.add((double) id);
    }
  }

  private static double[] toArray(List<Double> values) {
    return values.stream().mapToDouble(Double::doubleValue).toArray();
  }

  private static double averageDistance(Pose3d cameraPose, int... tagIds) {
    double total = 0.0;
    for (int id : tagIds) {
      Pose3d tagPose = FieldConstants.defaultAprilTagType.getLayout().getTagPose(id).orElseThrow();
      total += tagPose.getTranslation().getDistance(cameraPose.getTranslation());
    }
    return total / tagIds.length;
  }

  private static VisionIOInputs update(TestNorthstar camera) {
    VisionIOInputs inputs = new VisionIOInputs();
    camera.updateInputs(inputs, new AprilTagVisionIOInputs(), new ObjDetectVisionIOInputs());
    return inputs;
  }

  private static PoseObservation onlyObservation(TestNorthstar camera) {
    PoseObservation[] observations = update(camera).poseObservations;
    assertEquals(1, observations.length);
    return observations[0];
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
    assertEquals(enabled, RobotBase.isEnabled());
  }

  private static void assertPosesEqual(Pose3d expected, Pose3d actual) {
    assertEquals(
        0.0,
        expected.getTranslation().getDistance(actual.getTranslation()),
        EPSILON,
        "expected " + expected + " but was " + actual);
    assertEquals(
        expected.getRotation().getZ(),
        actual.getRotation().getZ(),
        EPSILON,
        "expected " + expected + " but was " + actual);
  }
}
