package first.lib.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.lib.RobotConfig;
import first.lib.util.FieldConstants;
import first.lib.util.RobotOdometry;
import first.lib.vision.VisionIO.AprilTagVisionIOInputs;
import first.lib.vision.VisionIO.ObjDetectVisionIOInputs;
import first.lib.vision.VisionIO.PoseObservation;
import first.lib.vision.VisionIO.PoseObservationType;
import first.lib.vision.VisionIO.VisionIOInputs;
import first.lib.vision.VisionIONorthstarSim.SimParameters;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Predicate;
import java.util.function.Supplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.SimHooks;

class VisionIONorthstarSimTest {
  private static final double EPSILON = 1e-6;
  private static final double LOOP_PERIOD_SECS = 0.02;

  // the camera is at the center of the robot, at about the height of the tags, facing forward
  private static final Transform3d ROBOT_TO_CAMERA =
      new Transform3d(new Translation3d(0.0, 0.0, 0.5), new Rotation3d());

  // no noise in the poses and no variation in the timing; the reprojection errors still vary
  private static final SimParameters NO_NOISE =
      SimParameters.DEFAULT.toBuilder()
          .latencyStdDevSecs(0.0)
          .droppedFrameProbability(0.0)
          .translationStdDevCoefficient(0.0)
          .rotationStdDevCoefficient(0.0)
          .outlierProbability(0.0)
          .build();

  private static int cameraCount = 0;

  /** Supplies the robot's estimated rotation, which is used to choose between single-tag poses. */
  private static class TestOdometry extends RobotOdometry {
    @Override
    public Pose2d getEstimatedPose() {
      return new Pose2d();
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

  private record Inputs(VisionIOInputs vision, AprilTagVisionIOInputs aprilTags) {}

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    RobotOdometry.setInstance(new TestOdometry());
    SimHooks.pauseTiming();
  }

  @Test
  void multiTagFramesRoundTripToTheTrueCameraPose() {
    VisionIONorthstarSim probe = createCamera(NO_NOISE, Pose2d::new);
    Pose2d robotPose = findPose(probe, 3.0, 0.0, 1);

    VisionIONorthstarSim camera = createCamera(NO_NOISE, () -> robotPose);
    List<PoseObservation> observations = runFor(camera, 0.2);

    assertTrue(observations.size() > 0);
    for (PoseObservation observation : observations) {
      assertEquals(PoseObservationType.MULTI_TAG, observation.type());
      assertTrue(observation.numTags() > 1);
      assertPosesEqual(getCameraPose(robotPose), observation.cameraPose());
    }
  }

  @Test
  void singleTagFramesIncludeTheMirroredPose() {
    VisionIONorthstarSim camera = createCamera(NO_NOISE, Pose2d::new);
    Pose2d robotPose = findPose(camera, 2.0, Math.toRadians(30.0), 2);
    Pose3d cameraPose = getCameraPose(robotPose);

    double[] frame = camera.generateFrame(robotPose, 0.0);
    Pose3d tagPose = getTagPose((int) frame[18]);

    assertEquals(2, (int) frame[0]);
    // the correct pose fits the tag better, and is first
    assertTrue(frame[1] < frame[9]);
    assertPosesEqual(cameraPose, getFramePose(frame, 2));
    assertPosesEqual(
        VisionIONorthstarSim.getMirroredCameraPose(cameraPose, tagPose), getFramePose(frame, 10));
    assertEquals(1, (int) frame[17]);
  }

  @Test
  void singleTagFramesRoundTripToTheTrueCameraPose() {
    VisionIONorthstarSim probe = createCamera(NO_NOISE, Pose2d::new);
    Pose2d robotPose = findPose(probe, 2.0, Math.toRadians(30.0), 2);

    VisionIONorthstarSim camera = createCamera(NO_NOISE, () -> robotPose);
    List<PoseObservation> observations = runFor(camera, 0.2);

    assertTrue(observations.size() > 0);
    for (PoseObservation observation : observations) {
      assertEquals(PoseObservationType.SINGLE_TAG, observation.type());
      assertPosesEqual(getCameraPose(robotPose), observation.cameraPose());
    }
  }

  @Test
  void theMirroredCameraPoseViewsTheTagFromTheOtherSide() {
    // a tag at the origin facing the positive x axis, viewed from 2 meters away, 30 degrees to the
    // tag's left
    Pose3d tagPose = new Pose3d();
    Pose3d cameraPose =
        new Pose3d(
            new Translation3d(2.0 * Math.cos(Math.PI / 6.0), 2.0 * Math.sin(Math.PI / 6.0), 0.0),
            new Rotation3d(0.0, 0.0, Math.toRadians(210.0)));

    Pose3d mirroredPose = VisionIONorthstarSim.getMirroredCameraPose(cameraPose, tagPose);

    assertPosesEqual(
        new Pose3d(
            new Translation3d(2.0 * Math.cos(Math.PI / 6.0), -2.0 * Math.sin(Math.PI / 6.0), 0.0),
            new Rotation3d(0.0, 0.0, Math.toRadians(150.0))),
        mirroredPose);

    // viewed straight on, the two poses are the same
    Pose3d straightOnPose =
        new Pose3d(new Translation3d(2.0, 0.0, 0.0), new Rotation3d(0.0, 0.0, Math.PI));
    assertPosesEqual(
        straightOnPose, VisionIONorthstarSim.getMirroredCameraPose(straightOnPose, tagPose));
  }

  @Test
  void aDistantTagViewedStraightOnIsAmbiguous() {
    // A narrow crop of the image, at the same focal length as the full image, so that only one tag
    // is in view even from far away.
    SimParameters cropped = NO_NOISE.toBuilder().horizontalFovDegrees(8.0).build();
    double focalLengthPixels = 960.0 / Math.tan(Math.toRadians(37.5));
    int croppedWidth = (int) Math.round(2.0 * focalLengthPixels * Math.tan(Math.toRadians(4.0)));
    VisionIONorthstarSim probe = createCamera(cropped, croppedWidth, Pose2d::new);

    Pose2d nearbyAtAnAngle = findPose(probe, 2.0, Math.toRadians(30.0), 2);
    Pose2d distantStraightOn = findPose(probe, 4.5, 0.0, 2);

    double nearbyAccepted =
        runFor(createCamera(cropped, croppedWidth, () -> nearbyAtAnAngle), 2.0).size() / 100.0;
    double distantAccepted =
        runFor(createCamera(cropped, croppedWidth, () -> distantStraightOn), 2.0).size() / 100.0;

    // VisionIONorthstar discards a single-tag frame unless one pose fits much better than the other
    assertTrue(nearbyAccepted > 0.9, "nearby accepted: " + nearbyAccepted);
    assertTrue(distantAccepted < 0.2, "distant accepted: " + distantAccepted);
  }

  @Test
  void framesAreCapturedAtTheFrameRateAndReceivedAfterTheLatency() {
    VisionIONorthstarSim probe = createCamera(NO_NOISE, Pose2d::new);
    Pose2d robotPose = findPose(probe, 3.0, 0.0, 1);

    VisionIONorthstarSim camera = createCamera(NO_NOISE, () -> robotPose);
    List<PoseObservation> observations = runFor(camera, 1.0);

    // one second at 50 frames per second, less the frames that haven't been received yet
    assertEquals(48, observations.size(), 2);
    for (PoseObservation observation : observations) {
      assertTrue(observation.latencySecs() >= NO_NOISE.latencyMeanSecs() - EPSILON);
      assertTrue(
          observation.latencySecs() <= NO_NOISE.latencyMeanSecs() + LOOP_PERIOD_SECS + EPSILON);
    }

    VisionIONorthstarSim throttledCamera = createCamera(NO_NOISE, () -> robotPose);
    throttledCamera.setThrottleFps(10.0);
    assertEquals(10, runFor(throttledCamera, 1.0).size(), 1);
  }

  @Test
  void resettingThePoseDiscardsFramesCapturedBeforeTheReset() {
    VisionIONorthstarSim probe = createCamera(NO_NOISE, Pose2d::new);
    Pose2d before = findPose(probe, 3.0, 0.0, 1);
    Pose2d after =
        findPose(
            probe,
            3.0,
            0.0,
            1,
            pose -> pose.getTranslation().getDistance(before.getTranslation()) > 1.0);

    AtomicReference<Pose2d> robotPose = new AtomicReference<>(before);
    VisionIONorthstarSim camera = createCamera(NO_NOISE, robotPose::get);

    // capture a frame, and reset the pose before the frame is received
    update(camera);
    robotPose.set(after);
    List<PoseObservation> observations = runFor(camera, 0.2);

    assertTrue(observations.size() > 0);
    for (PoseObservation observation : observations) {
      assertPosesEqual(getCameraPose(after), observation.cameraPose());
    }
  }

  @Test
  void framesWithoutTagsAreBlank() {
    // outside of the field's corner, facing away from it
    Pose2d robotPose = new Pose2d(-5.0, -5.0, Rotation2d.fromDegrees(225.0));
    VisionIONorthstarSim camera = createCamera(NO_NOISE, () -> robotPose);

    assertEquals(0, camera.generateFrame(robotPose, 0.0)[0]);

    update(camera);
    SimHooks.stepTiming(0.1);
    Inputs inputs = update(camera);
    assertTrue(inputs.vision().connected);
    assertTrue(inputs.vision().receivingFrames);
    assertEquals(0, inputs.vision().poseObservations.length);
    assertEquals("Nominal", inputs.vision().thermalPressure);
    assertEquals(50, inputs.aprilTags().fps);
  }

  @Test
  void noiseGrowsWithTheSquareOfTheDistanceAndWithSpeedAndShrinksWithTheNumberOfTags() {
    SimParameters noisy = SimParameters.DEFAULT.toBuilder().outlierProbability(0.0).build();
    VisionIONorthstarSim camera = createCamera(noisy, Pose2d::new);
    Pose2d robotPose = findPose(camera, 3.0, 0.0, 1);
    Pose3d cameraPose = getCameraPose(robotPose);

    double[] frame = camera.generateFrame(robotPose, 0.0);
    int tagCount = (int) frame[9];
    double totalDistance = 0.0;
    for (int i = 0; i < tagCount; i++) {
      totalDistance +=
          getTagPose((int) frame[10 + i]).getTranslation().getDistance(cameraPose.getTranslation());
    }
    double averageDistance = totalDistance / tagCount;
    double expectedStillStdDev =
        noisy.translationStdDevCoefficient() * averageDistance * averageDistance / tagCount;

    for (double cameraSpeed : new double[] {0.0, 1.0, 3.0}) {
      double expectedStdDev =
          expectedStillStdDev * (1.0 + noisy.noiseIncreasePerMetersPerSecond() * cameraSpeed);
      assertEquals(
          expectedStdDev,
          measureTranslationStdDev(camera, robotPose, cameraSpeed),
          0.1 * expectedStdDev,
          "camera speed: " + cameraSpeed);
    }
  }

  @Test
  void singleTagAmbiguityIsLargerWhileMoving() {
    VisionIONorthstarSim camera = createCamera(NO_NOISE, Pose2d::new);
    Pose2d robotPose = findPose(camera, 1.5, Math.toRadians(40.0), 2);

    double still = getAmbiguousFraction(camera, robotPose, 0.0);
    double moving = getAmbiguousFraction(camera, robotPose, 2.0);

    // in the match log, close tags viewed at an angle were ambiguous about 9% of the time while
    // still and 20% to 50% of the time while driving
    assertTrue(still < 0.05, "still: " + still);
    assertTrue(moving > 0.15, "moving: " + moving);
  }

  /**
   * Returns the fraction of the single-tag frames that VisionIONorthstar accepts whose correct pose
   * has an ambiguity of at least AMBIGUITY_THRESHOLD, which Vision rejects.
   */
  private static double getAmbiguousFraction(
      VisionIONorthstarSim camera, Pose2d robotPose, double cameraSpeed) {
    Pose3d cameraPose = getCameraPose(robotPose);
    int accepted = 0;
    int ambiguous = 0;
    for (int i = 0; i < 2000; i++) {
      double[] frame = camera.generateFrame(robotPose, cameraSpeed);
      double error0 = frame[1];
      double error1 = frame[9];
      // VisionIONorthstar discards the frame unless one pose fits much better than the other
      if (!(error0 < error1 * VisionConstants.SINGLE_TAG_SOLUTION_ERROR_RATIO
          || error1 < error0 * VisionConstants.SINGLE_TAG_SOLUTION_ERROR_RATIO)) {
        continue;
      }
      accepted++;
      // while enabled, it chooses the pose that agrees with the gyro, which is the correct one
      boolean firstIsCorrect =
          getFramePose(frame, 2).getTranslation().getDistance(cameraPose.getTranslation())
              < EPSILON;
      if ((firstIsCorrect ? error0 : error1) >= VisionConstants.AMBIGUITY_THRESHOLD) {
        ambiguous++;
      }
    }
    return (double) ambiguous / accepted;
  }

  /** Returns the standard deviation of the noise in each axis of a multi-tag frame's position. */
  private static double measureTranslationStdDev(
      VisionIONorthstarSim camera, Pose2d robotPose, double cameraSpeed) {
    Pose3d cameraPose = getCameraPose(robotPose);
    double sumOfSquares = 0.0;
    int samples = 4000;
    for (int i = 0; i < samples; i++) {
      Translation3d error =
          getFramePose(camera.generateFrame(robotPose, cameraSpeed), 2)
              .getTranslation()
              .minus(cameraPose.getTranslation());
      sumOfSquares += error.getX() * error.getX() + error.getY() * error.getY();
      sumOfSquares += error.getZ() * error.getZ();
    }
    return Math.sqrt(sumOfSquares / (3.0 * samples));
  }

  private static VisionIONorthstarSim createCamera(
      SimParameters parameters, Supplier<Pose2d> poseSupplier) {
    return createCamera(parameters, 1920, poseSupplier);
  }

  private static VisionIONorthstarSim createCamera(
      SimParameters parameters, int width, Supplier<Pose2d> poseSupplier) {
    RobotConfig.CameraConfig config =
        RobotConfig.CameraConfig.builder()
            .robotToCameraTransform(ROBOT_TO_CAMERA)
            .id("test")
            .location("Test" + cameraCount++)
            .width(width)
            .height(1200)
            .stdDevFactor(1.0)
            .build();
    return new VisionIONorthstarSim(
        FieldConstants.defaultAprilTagType, config, poseSupplier, parameters, new Random(3061));
  }

  private static Inputs update(VisionIONorthstarSim camera) {
    Inputs inputs = new Inputs(new VisionIOInputs(), new AprilTagVisionIOInputs());
    camera.updateInputs(inputs.vision(), inputs.aprilTags(), new ObjDetectVisionIOInputs());
    return inputs;
  }

  /** Runs the camera for the specified time and returns the pose observations it reports. */
  private static List<PoseObservation> runFor(VisionIONorthstarSim camera, double seconds) {
    List<PoseObservation> observations = new ArrayList<>();
    for (int i = 0; i < Math.round(seconds / LOOP_PERIOD_SECS); i++) {
      SimHooks.stepTiming(LOOP_PERIOD_SECS);
      observations.addAll(List.of(update(camera).vision().poseObservations));
    }
    return observations;
  }

  private static Pose2d findPose(
      VisionIONorthstarSim camera, double distance, double viewingAngle, int poseCount) {
    return findPose(camera, distance, viewingAngle, poseCount, pose -> true);
  }

  /**
   * Returns a robot pose from which the camera faces one of the tags, at the specified distance and
   * viewing angle, and from which its frames contain the specified number of camera poses: 1 if it
   * sees multiple tags and 2 if it sees a single tag.
   */
  private static Pose2d findPose(
      VisionIONorthstarSim camera,
      double distance,
      double viewingAngle,
      int poseCount,
      Predicate<Pose2d> filter) {
    for (FieldTag tag : FieldConstants.defaultAprilTagType.getLayout().getTags()) {
      for (double side : new double[] {1.0, -1.0}) {
        double direction = tag.getPose().getRotation().getZ() + side * viewingAngle;
        Translation2d cameraPosition =
            tag.getPose()
                .getTranslation()
                .toTranslation2d()
                .plus(new Translation2d(distance, new Rotation2d(direction)));
        Pose2d pose = new Pose2d(cameraPosition, new Rotation2d(direction + Math.PI));
        if ((int) camera.generateFrame(pose, 0.0)[0] == poseCount && filter.test(pose)) {
          return pose;
        }
      }
    }
    throw new AssertionError("no pose found");
  }

  private static Pose3d getCameraPose(Pose2d robotPose) {
    return new Pose3d(robotPose).plus(ROBOT_TO_CAMERA);
  }

  private static Pose3d getTagPose(int id) {
    return FieldConstants.defaultAprilTagType.getLayout().getTagPose(id).orElseThrow();
  }

  private static Pose3d getFramePose(double[] frame, int index) {
    return new Pose3d(
        frame[index],
        frame[index + 1],
        frame[index + 2],
        new Rotation3d(
            new Quaternion(
                frame[index + 3], frame[index + 4], frame[index + 5], frame[index + 6])));
  }

  private static void assertPosesEqual(Pose3d expected, Pose3d actual) {
    assertEquals(
        0.0,
        expected.getTranslation().getDistance(actual.getTranslation()),
        EPSILON,
        "expected " + expected + " but was " + actual);
    assertEquals(
        0.0,
        actual.getRotation().relativeTo(expected.getRotation()).getAngle(),
        EPSILON,
        "expected " + expected + " but was " + actual);
  }
}
