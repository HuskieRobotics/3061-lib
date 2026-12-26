package first.lib.vision;

import static first.lib.vision.VisionConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.lib.RobotConfig.CameraConfig;
import first.lib.util.FieldConstants;
import first.lib.util.RobotOdometry;
import first.lib.vision.VisionIO.AprilTagVisionIOInputs;
import first.lib.vision.VisionIO.ObjDetectVisionIOInputs;
import first.lib.vision.VisionIO.PoseObservation;
import first.lib.vision.VisionIO.PoseObservationType;
import first.lib.vision.VisionIO.VisionIOInputs;
import first.robot.configs.DefaultRobotConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * Tests which of the cameras' pose observations Vision adds to the pose estimate, and how much it
 * trusts each one. The cameras are fakes that report the observations each test gives them, and the
 * pose estimator is a fake that records the measurements that Vision adds to it.
 */
class VisionTest {
  private static final double EPSILON = 1e-9;
  private static final double LOOP_PERIOD_SECS = 0.02;

  // the front camera is at the center of the robot, half a meter up, facing forward; the back
  // camera is 0.3 m behind the center, facing backward, and is trusted half as much
  private static final Transform3d ROBOT_TO_FRONT_CAMERA =
      new Transform3d(new Translation3d(0.0, 0.0, 0.5), new Rotation3d());
  private static final Transform3d ROBOT_TO_BACK_CAMERA =
      new Transform3d(new Translation3d(-0.3, 0.0, 0.5), new Rotation3d(0.0, 0.0, Math.PI));
  private static final int FRONT = 0;
  private static final int BACK = 1;

  // a pose in the middle of the field, which the gyro agrees with unless a test says otherwise
  private static final Pose2d ROBOT_POSE = new Pose2d(4.0, 3.0, Rotation2d.fromRadians(0.3));

  // a heading far enough from the robot's that a single-tag pose is rejected while enabled
  private static final Rotation2d DISAGREEING_HEADING =
      ROBOT_POSE.getRotation().plus(Rotation2d.fromDegrees(ROTATION_THRESHOLD_DEGREES + 5.0));

  private static final TestOdometry odometry = new TestOdometry();
  private static final FakeCamera[] cameras = {new FakeCamera(), new FakeCamera()};

  // WPILib allows each alert to be created only once; so, the tests share one Vision, which
  // resetVision restores before each test
  private static Vision vision;

  /** A robot with two cameras, configured as described above. */
  private static class TestRobotConfig extends DefaultRobotConfig {
    @Override
    public CameraConfig[] getCameraConfigs() {
      return new CameraConfig[] {
        CameraConfig.builder()
            .robotToCameraTransform(ROBOT_TO_FRONT_CAMERA)
            .id("front")
            .location("Front")
            .stdDevFactor(1.0)
            .build(),
        CameraConfig.builder()
            .robotToCameraTransform(ROBOT_TO_BACK_CAMERA)
            .id("back")
            .location("Back")
            .stdDevFactor(2.0)
            .build()
      };
    }
  }

  /** A pose observation and the camera that reports it. */
  private record Frame(int camera, PoseObservation observation) {}

  /** A measurement that Vision added to the pose estimate. */
  private record Measurement(
      Pose2d pose, double timestamp, double latencyAdjustment, Matrix<N3, N1> stdDevs) {}

  /** Supplies the gyro's heading and records the measurements that Vision adds. */
  private static class TestOdometry extends RobotOdometry {
    private Rotation2d heading = ROBOT_POSE.getRotation();
    private final List<Measurement> measurements = new ArrayList<>();

    @Override
    public Pose2d getEstimatedPose() {
      return new Pose2d(0.0, 0.0, heading);
    }

    @Override
    public void addVisionMeasurement(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        double latencyAdjustmentSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs) {
      measurements.add(
          new Measurement(
              visionRobotPoseMeters,
              timestampSeconds,
              latencyAdjustmentSeconds,
              visionMeasurementStdDevs));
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

  /**
   * A camera that reports the observations that the test gives it. Its other methods are the
   * generated blank IO's no-ops.
   */
  private static class FakeCamera extends VisionIOBlank {
    private final List<PoseObservation> observations = new ArrayList<>();

    @Override
    public void updateInputs(
        VisionIOInputs inputs,
        AprilTagVisionIOInputs aprilTagInputs,
        ObjDetectVisionIOInputs objDetectInputs) {
      inputs.connected = true;
      inputs.receivingFrames = !observations.isEmpty();
      inputs.poseObservations = observations.toArray(new PoseObservation[0]);
      observations.clear();
    }
  }

  @BeforeAll
  static void createVision() {
    assertTrue(HAL.initialize());
    new TestRobotConfig();
    RobotOdometry.setInstance(odometry);
    RobotState.observeUserProgramStarting();
    SimHooks.pauseTiming();
    // start well after time zero, so that no observation is from before the robot started
    SimHooks.stepTiming(5.0);
    vision = new Vision(cameras);
  }

  @BeforeEach
  void resetVision() {
    vision.enable(true);
    vision.specifyCamerasToConsider(List.of(FRONT, BACK));
    // let the previous test's best pose become too old to use
    SimHooks.stepTiming(BEST_POSE_TIME_THRESHOLD_SECS + LOOP_PERIOD_SECS);
    odometry.heading = ROBOT_POSE.getRotation();
    odometry.measurements.clear();
    setEnabled(true);
  }

  @Test
  void aMultiTagObservationIsAddedToThePoseEstimate() {
    Frame frame = multiTag(FRONT, ROBOT_POSE, 1.0, 2, 3.0);

    Measurement measurement = onlyMeasurement(frame);

    assertPosesEqual(ROBOT_POSE, measurement.pose());
    assertEquals(frame.observation().timestamp(), measurement.timestamp(), EPSILON);
    assertEquals(0.0, measurement.latencyAdjustment(), EPSILON);
    assertTrue(measurement.stdDevs().get(0, 0) > 0.0);
    assertTrue(Double.isFinite(measurement.stdDevs().get(2, 0)));
  }

  @Test
  void theBackCamerasPoseIsConvertedToTheRobotsPose() {
    Measurement measurement = onlyMeasurement(multiTag(BACK, ROBOT_POSE, 1.0, 2, 3.0));

    assertPosesEqual(ROBOT_POSE, measurement.pose());
  }

  @Test
  void aMultiTagObservationWithTooLargeAReprojectionErrorIsRejected() {
    assertRejected(multiTag(FRONT, ROBOT_POSE, REPROJECTION_ERROR_THRESHOLD, 2, 3.0));
    onlyMeasurement(multiTag(FRONT, ROBOT_POSE, REPROJECTION_ERROR_THRESHOLD - 0.01, 2, 3.0));
  }

  @Test
  void aSingleTagObservationThatIsTooAmbiguousIsRejected() {
    assertRejected(singleTag(FRONT, ROBOT_POSE, AMBIGUITY_THRESHOLD, 3.0));
    onlyMeasurement(singleTag(FRONT, ROBOT_POSE, AMBIGUITY_THRESHOLD - 0.01, 3.0));
  }

  @Test
  void aPoseOffTheFieldIsRejected() {
    // a little past the wall, within the margin for error, is still on the field; the origin is the
    // center of the field, so the walls are at x = ±fieldLength / 2 and y = ±fieldWidth / 2
    double margin = FIELD_BORDER_MARGIN_METERS;
    double endWall = FieldConstants.fieldLength / 2.0;
    onlyMeasurement(multiTag(FRONT, poseAt(-endWall - margin + 0.1, 3.0), 1.0, 2, 3.0));
    assertRejected(multiTag(FRONT, poseAt(-endWall - margin - 0.1, 3.0), 1.0, 2, 3.0));
    onlyMeasurement(multiTag(FRONT, poseAt(endWall + margin - 0.1, 3.0), 1.0, 2, 3.0));
    assertRejected(multiTag(FRONT, poseAt(endWall + margin + 0.1, 3.0), 1.0, 2, 3.0));
    double pastTheSideWall = FieldConstants.fieldWidth / 2.0 + margin + 0.1;
    assertRejected(multiTag(FRONT, poseAt(4.0, pastTheSideWall), 1.0, 2, 3.0));
    assertRejected(multiTag(FRONT, poseAt(4.0, -pastTheSideWall), 1.0, 2, 3.0));

    // a robot can't float above the carpet or sink below it
    assertRejected(multiTag(FRONT, ROBOT_POSE, MAX_Z_ERROR_METERS + 0.1, 1.0, 2, 3.0));
    assertRejected(multiTag(FRONT, ROBOT_POSE, -MAX_Z_ERROR_METERS - 0.1, 1.0, 2, 3.0));
  }

  @Test
  void whileEnabledASingleTagPoseThatDisagreesWithTheGyroIsNotAddedButCanResetThePose() {
    odometry.heading = DISAGREEING_HEADING;

    assertRejected(singleTag(FRONT, ROBOT_POSE, 0.1, 3.0));

    // resetting the pose to vision's ignores the gyro, which may be what's wrong
    Pose3d bestPose = vision.getBestRobotPose();
    assertNotNull(bestPose);
    assertPosesEqual(ROBOT_POSE, bestPose.toPose2d());
  }

  @Test
  void whileDisabledASingleTagPoseThatDisagreesWithTheGyroIsAdded() {
    setEnabled(false);
    odometry.heading = DISAGREEING_HEADING;

    onlyMeasurement(singleTag(FRONT, ROBOT_POSE, 0.1, 3.0));
  }

  @Test
  void aMultiTagPoseThatDisagreesWithTheGyroIsAdded() {
    odometry.heading = DISAGREEING_HEADING;

    onlyMeasurement(multiTag(FRONT, ROBOT_POSE, 1.0, 2, 3.0));
  }

  @Test
  void observationsFromCamerasThatArentConsideredAreIgnored() {
    vision.specifyCamerasToConsider(List.of(BACK));

    assertRejected(multiTag(FRONT, ROBOT_POSE, 1.0, 2, 3.0));
    assertNull(vision.getBestRobotPose());
    onlyMeasurement(multiTag(BACK, ROBOT_POSE, 1.0, 2, 3.0));
  }

  @Test
  void nothingIsAddedWhileVisionIsDisabled() {
    vision.enable(false);

    assertRejected(multiTag(FRONT, ROBOT_POSE, 1.0, 2, 3.0));
    assertNull(vision.getBestRobotPose());
  }

  @Test
  void anObservationFromTheFutureIsIgnored() {
    // this can happen after the robot code restarts and receives frames from before the restart
    double future = Timer.getTimestamp() + 0.1;

    assertRejected(
        observation(
            FRONT, ROBOT_POSE, 0.0, future, 1.0, 0.0, 2, 3.0, PoseObservationType.MULTI_TAG));
  }

  @Test
  void anObservationNoNewerThanTheLastFromTheSameCameraIsIgnored() {
    Frame first = multiTag(FRONT, ROBOT_POSE, 1.0, 2, 3.0);
    onlyMeasurement(first);

    // the same frame again, as can happen when a frame is received twice
    assertRejected(first);

    // but another camera's observation from the same time is used
    double timestamp = first.observation().timestamp();
    onlyMeasurement(
        observation(
            BACK, ROBOT_POSE, 0.0, timestamp, 1.0, 0.0, 2, 3.0, PoseObservationType.MULTI_TAG));
  }

  @Test
  void trustFallsWithTheSquareOfTheDistanceAndGrowsWithTheNumberOfTags() {
    double near = xyStdDev(multiTag(FRONT, ROBOT_POSE, 1.0, 2, 2.0));
    double far = xyStdDev(multiTag(FRONT, ROBOT_POSE, 1.0, 2, 4.0));
    double moreTags = xyStdDev(multiTag(FRONT, ROBOT_POSE, 1.0, 4, 2.0));

    assertEquals(4.0, far / near, 1e-6);
    assertEquals(0.5, moreTags / near, 1e-6);
  }

  @Test
  void aMultiTagObservationThatFitsWorseIsTrustedLess() {
    double good = xyStdDev(multiTag(FRONT, ROBOT_POSE, 1.0, 2, 3.0));
    double worse = xyStdDev(multiTag(FRONT, ROBOT_POSE, 2.0, 2, 3.0));

    assertEquals(2.0, worse / good, 1e-6);
  }

  @Test
  void aMultiTagObservationThatFitsPerfectlyIsNotTreatedAsExact() {
    Measurement perfect = onlyMeasurement(multiTag(FRONT, ROBOT_POSE, 0.0, 2, 3.0));
    Measurement atTheFloor =
        onlyMeasurement(multiTag(FRONT, ROBOT_POSE, MIN_REPROJECTION_ERROR_PIXELS, 2, 3.0));

    // a standard deviation of zero would make the pose estimator jump to this pose
    assertTrue(perfect.stdDevs().get(0, 0) > 0.0);
    assertTrue(perfect.stdDevs().get(2, 0) > 0.0);
    assertEquals(atTheFloor.stdDevs().get(0, 0), perfect.stdDevs().get(0, 0), EPSILON);
    assertEquals(atTheFloor.stdDevs().get(2, 0), perfect.stdDevs().get(2, 0), EPSILON);
  }

  @Test
  void whileDisabledASingleTagObservationsHeadingIsNotTreatedAsExact() {
    setEnabled(false);

    // Northstar reports a single-tag observation's reprojection error as zero
    Measurement measurement = onlyMeasurement(singleTag(FRONT, ROBOT_POSE, 0.1, 3.0));

    assertTrue(measurement.stdDevs().get(2, 0) > 0.0);
  }

  @Test
  void whileDisabledAMoreAmbiguousSingleTagsHeadingIsTrustedLess() {
    setEnabled(false);

    // like its position, a single tag's heading is trusted according to its ambiguity, which is
    // offset by 0.1
    double clear = onlyMeasurement(singleTag(FRONT, ROBOT_POSE, 0.0, 3.0)).stdDevs().get(2, 0);
    double ambiguous = onlyMeasurement(singleTag(FRONT, ROBOT_POSE, 0.3, 3.0)).stdDevs().get(2, 0);

    assertEquals((0.3 + 0.1) / 0.1, ambiguous / clear, 1e-6);
  }

  @Test
  void aMoreAmbiguousSingleTagObservationIsTrustedLess() {
    // the ambiguity is offset by 0.1 so that even an unambiguous observation isn't trusted fully
    double clear = xyStdDev(singleTag(FRONT, ROBOT_POSE, 0.0, 3.0));
    double ambiguous = xyStdDev(singleTag(FRONT, ROBOT_POSE, 0.3, 3.0));

    assertEquals((0.3 + 0.1) / 0.1, ambiguous / clear, 1e-6);
  }

  @Test
  void aCameraWithALargerStdDevFactorIsTrustedLess() {
    double front = xyStdDev(multiTag(FRONT, ROBOT_POSE, 1.0, 2, 3.0));
    double back = xyStdDev(multiTag(BACK, ROBOT_POSE, 1.0, 2, 3.0));

    assertEquals(2.0, back / front, 1e-6);
  }

  @Test
  void aSingleTagObservationCorrectsTheHeadingOnlyWhileDisabled() {
    Measurement enabled = onlyMeasurement(singleTag(FRONT, ROBOT_POSE, 0.1, 3.0));
    assertEquals(Double.POSITIVE_INFINITY, enabled.stdDevs().get(2, 0));

    setEnabled(false);
    Measurement disabled = onlyMeasurement(singleTag(FRONT, ROBOT_POSE, 0.1, 3.0));
    assertTrue(Double.isFinite(disabled.stdDevs().get(2, 0)));
  }

  @Test
  void theBestPoseForAResetIsTheMostTrustedRecentOne() {
    Pose2d nearPose = poseAt(4.0, 3.0);
    Pose2d farPose = poseAt(4.1, 3.0);
    onlyMeasurement(multiTag(FRONT, nearPose, 1.0, 2, 2.0));
    onlyMeasurement(multiTag(FRONT, farPose, 1.0, 2, 4.0));

    // the nearer observation is trusted more, so it's kept
    assertPosesEqual(nearPose, vision.getBestRobotPose().toPose2d());

    // until it's too old to use
    SimHooks.stepTiming(BEST_POSE_TIME_THRESHOLD_SECS + LOOP_PERIOD_SECS);
    assertNull(vision.getBestRobotPose());
  }

  /** Returns a pose at the specified position, facing the direction that the gyro reports. */
  private static Pose2d poseAt(double x, double y) {
    return new Pose2d(x, y, ROBOT_POSE.getRotation());
  }

  /** Returns a multi-tag observation, captured just now, of the robot at the specified pose. */
  private static Frame multiTag(
      int camera, Pose2d robotPose, double reprojectionError, int numTags, double distance) {
    return multiTag(camera, robotPose, 0.0, reprojectionError, numTags, distance);
  }

  /**
   * Returns a multi-tag observation, captured just now, of the robot at the specified pose and
   * height above the carpet.
   */
  private static Frame multiTag(
      int camera,
      Pose2d robotPose,
      double robotHeight,
      double reprojectionError,
      int numTags,
      double distance) {
    return observation(
        camera,
        robotPose,
        robotHeight,
        capturedJustNow(),
        reprojectionError,
        0.0,
        numTags,
        distance,
        PoseObservationType.MULTI_TAG);
  }

  /** Returns a single-tag observation, captured just now, of the robot at the specified pose. */
  private static Frame singleTag(int camera, Pose2d robotPose, double ambiguity, double distance) {
    return observation(
        camera,
        robotPose,
        0.0,
        capturedJustNow(),
        0.0,
        ambiguity,
        1,
        distance,
        PoseObservationType.SINGLE_TAG);
  }

  /**
   * Returns the time at which an observation reported in the next iteration was captured. Each
   * iteration steps the time forward (refer to run), so each observation is newer than the last.
   */
  private static double capturedJustNow() {
    return Timer.getTimestamp() + LOOP_PERIOD_SECS / 2.0;
  }

  /**
   * Returns an observation of the robot at the specified pose and height above the carpet, as the
   * specified camera would report it.
   */
  private static Frame observation(
      int camera,
      Pose2d robotPose,
      double robotHeight,
      double timestamp,
      double reprojectionError,
      double ambiguity,
      int numTags,
      double distance,
      PoseObservationType type) {
    Transform3d robotToCamera = camera == FRONT ? ROBOT_TO_FRONT_CAMERA : ROBOT_TO_BACK_CAMERA;
    Pose3d robotPose3d =
        new Pose3d(
            new Translation3d(robotPose.getX(), robotPose.getY(), robotHeight),
            new Rotation3d(robotPose.getRotation()));
    return new Frame(
        camera,
        new PoseObservation(
            timestamp,
            robotPose3d.plus(robotToCamera),
            0.0,
            ambiguity,
            reprojectionError,
            0L,
            numTags,
            distance,
            type));
  }

  /**
   * Gives the frame's observation to its camera, runs Vision once, and returns the measurement that
   * Vision added.
   */
  private Measurement onlyMeasurement(Frame frame) {
    run(frame);
    assertEquals(1, odometry.measurements.size(), "measurements added");
    return odometry.measurements.get(0);
  }

  /**
   * Gives the frame's observation to its camera, runs Vision once, and checks that none was added.
   */
  private void assertRejected(Frame frame) {
    run(frame);
    assertEquals(0, odometry.measurements.size(), "measurements added");
  }

  /** Runs one iteration in which the frame's camera reports the frame's observation. */
  private void run(Frame frame) {
    odometry.measurements.clear();
    SimHooks.stepTiming(LOOP_PERIOD_SECS);
    cameras[frame.camera()].observations.add(frame.observation());
    vision.periodic();
  }

  private double xyStdDev(Frame frame) {
    return onlyMeasurement(frame).stdDevs().get(0, 0);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
    assertEquals(enabled, RobotBase.isEnabled());
  }

  private static void assertPosesEqual(Pose2d expected, Pose2d actual) {
    assertEquals(expected.getX(), actual.getX(), 1e-6, "x");
    assertEquals(expected.getY(), actual.getY(), 1e-6, "y");
    assertEquals(
        expected.getRotation().getDegrees(), actual.getRotation().getDegrees(), 1e-6, "heading");
  }
}
