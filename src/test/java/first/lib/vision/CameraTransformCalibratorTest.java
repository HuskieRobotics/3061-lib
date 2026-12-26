package first.lib.vision;

import static first.lib.vision.VisionConstants.AMBIGUITY_THRESHOLD;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.lib.vision.CameraTransformCalibrator.Result;
import first.lib.vision.VisionIO.PoseObservation;
import first.lib.vision.VisionIO.PoseObservationType;
import first.robot.configs.DefaultRobotConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Tests the camera transform calibration (#197), which averages many observations, taken while the
 * robot sits at a known pose, into a robot-to-camera transform that is copied into a robot config.
 */
class CameraTransformCalibratorTest {

  // the robot's known pose for calibration, and the camera's true transform: 30 cm forward, 20 cm
  // left, and 50 cm up, pitched up 15 degrees and turned 30 degrees left
  private static final Pose3d CALIBRATION_POSE =
      new Pose3d(3.0, 2.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(90.0)));
  private static final Transform3d TRUE_TRANSFORM =
      new Transform3d(
          new Translation3d(0.30, 0.20, 0.50),
          new Rotation3d(0.0, Math.toRadians(-15.0), Math.toRadians(30.0)));

  // how close an average of a few hundred noisy samples should be to the true transform
  private static final double TRANSLATION_TOLERANCE_METERS = 0.003;
  private static final double ROTATION_TOLERANCE_DEGREES = 0.2;

  /**
   * A robot with two cameras: one whose configured transform is the true one rounded, and one
   * without a calibration pose.
   */
  private static class TestRobotConfig extends DefaultRobotConfig {
    @Override
    public CameraConfig[] getCameraConfigs() {
      return new CameraConfig[] {
        CameraConfig.builder()
            .robotToCameraTransform(
                new Transform3d(
                    new Translation3d(0.3, 0.2, 0.5),
                    new Rotation3d(0.0, Math.toRadians(-15.0), Math.toRadians(30.0))))
            .poseForRobotToCameraTransformCalibration(CALIBRATION_POSE)
            .id("front")
            .location("Front")
            .stdDevFactor(1.0)
            .build(),
        CameraConfig.builder()
            .robotToCameraTransform(TRUE_TRANSFORM)
            .id("back")
            .location("Back")
            .stdDevFactor(1.0)
            .build()
      };
    }
  }

  @BeforeAll
  static void setUp() {
    new TestRobotConfig();
  }

  /**
   * Returns samples of the transform with noise: 1 cm in each direction and 0.5 degrees about each
   * axis.
   */
  private static List<Transform3d> noisySamples(Transform3d transform, int count, Random random) {
    List<Transform3d> samples = new ArrayList<>();
    for (int i = 0; i < count; i++) {
      Translation3d translationNoise =
          new Translation3d(
              0.01 * random.nextGaussian(),
              0.01 * random.nextGaussian(),
              0.01 * random.nextGaussian());
      Rotation3d rotationNoise =
          new Rotation3d(
              Math.toRadians(0.5 * random.nextGaussian()),
              Math.toRadians(0.5 * random.nextGaussian()),
              Math.toRadians(0.5 * random.nextGaussian()));
      samples.add(
          new Transform3d(
              transform.getTranslation().plus(translationNoise),
              transform.getRotation().rotateBy(rotationNoise)));
    }
    return samples;
  }

  /** Returns the observation of the camera's pose that the specified sample implies. */
  private static PoseObservation observation(
      Transform3d sample, PoseObservationType type, double ambiguity) {
    return new PoseObservation(
        0.0,
        CALIBRATION_POSE.plus(sample),
        0.0,
        ambiguity,
        0.5,
        0L,
        type == PoseObservationType.SINGLE_TAG ? 1 : 2,
        2.0,
        type);
  }

  private static void assertNear(Transform3d expected, Transform3d actual) {
    assertEquals(
        0.0,
        expected.getTranslation().getDistance(actual.getTranslation()),
        TRANSLATION_TOLERANCE_METERS,
        "translation");
    assertEquals(
        0.0,
        Math.toDegrees(actual.getRotation().relativeTo(expected.getRotation()).getAngle()),
        ROTATION_TOLERANCE_DEGREES,
        "rotation");
  }

  @Test
  void noisyObservationsAverageToTheTrueTransform() {
    Result result =
        CameraTransformCalibrator.average(noisySamples(TRUE_TRANSFORM, 200, new Random(1)));

    assertNear(TRUE_TRANSFORM, result.average());
    assertEquals(200, result.sampleCount());
    assertEquals(0, result.outlierCount());
    // the noise was 1 cm in each direction
    for (double stdDevMeters : result.translationStdDevsMeters()) {
      assertEquals(0.01, stdDevMeters, 0.002);
    }
  }

  @Test
  void wildOutliersDontMoveTheAverage() {
    // 10% of the samples are far off: half 50 cm away, half turned another 30 degrees
    Random random = new Random(2);
    List<Transform3d> samples = noisySamples(TRUE_TRANSFORM, 180, random);
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 10, random)) {
      samples.add(sample.plus(new Transform3d(0.5, 0.0, 0.0, new Rotation3d())));
    }
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 10, random)) {
      samples.add(
          new Transform3d(
              sample.getTranslation(),
              sample.getRotation().rotateBy(new Rotation3d(0.0, 0.0, Math.toRadians(30.0)))));
    }

    Result result = CameraTransformCalibrator.average(samples);

    assertNear(TRUE_TRANSFORM, result.average());
    assertEquals(180, result.sampleCount());
    assertEquals(20, result.outlierCount());
  }

  @Test
  void aCameraFacingBackwardAveragesToBackward() {
    // yaws scattered around 180 degrees wrap between -180 and 180; averaging the yaw angles would
    // give about 0, facing forward
    Transform3d facingBackward =
        new Transform3d(
            new Translation3d(-0.30, 0.0, 0.50), new Rotation3d(0.0, 0.0, Math.toRadians(179.5)));

    Result result =
        CameraTransformCalibrator.average(noisySamples(facingBackward, 200, new Random(3)));

    assertNear(facingBackward, result.average());
    assertTrue(result.average().getRotation().getQuaternion().getW() >= 0.0);
  }

  @Test
  void aRotationReportedWithEitherSignOfItsQuaternionAveragesTheSame() {
    // q and -q are the same rotation, and a camera's pose can be reported either way (e.g., a pose
    // decoded with a non-negative W flips sign when the camera faces close to 180 degrees on the
    // field); report every other sample with the opposite sign
    List<Transform3d> samples = new ArrayList<>();
    List<Transform3d> noisy = noisySamples(TRUE_TRANSFORM, 200, new Random(9));
    for (int i = 0; i < noisy.size(); i++) {
      Transform3d sample = noisy.get(i);
      Rotation3d rotation =
          i % 2 == 0
              ? sample.getRotation()
              : new Rotation3d(sample.getRotation().getQuaternion().times(-1.0));
      samples.add(new Transform3d(sample.getTranslation(), rotation));
    }

    Result result = CameraTransformCalibrator.average(samples);

    assertNear(TRUE_TRANSFORM, result.average());
    assertEquals(0, result.outlierCount());
  }

  @Test
  void ambiguousSingleTagObservationsArentUsed() {
    CameraTransformCalibrator calibrator = new CameraTransformCalibrator(1);
    calibrator.start();
    Random random = new Random(4);
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 50, random)) {
      calibrator.addObservation(0, observation(sample, PoseObservationType.SINGLE_TAG, 0.1));
    }
    // ambiguous single-tag observations of the other possible pose, 20 cm and 10 degrees off
    Transform3d otherPose =
        TRUE_TRANSFORM.plus(
            new Transform3d(0.0, 0.2, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(10.0))));
    for (Transform3d sample : noisySamples(otherPose, 30, random)) {
      calibrator.addObservation(
          0, observation(sample, PoseObservationType.SINGLE_TAG, AMBIGUITY_THRESHOLD + 0.1));
    }

    Result result = calibrator.finish().get(0).orElseThrow();

    assertEquals(50, result.sampleCount());
    assertEquals(0, result.outlierCount());
    assertNear(TRUE_TRANSFORM, result.average());
  }

  @Test
  void ambiguityDoesntDiscardMultiTagObservations() {
    CameraTransformCalibrator calibrator = new CameraTransformCalibrator(1);
    calibrator.start();
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 50, new Random(5))) {
      calibrator.addObservation(
          0, observation(sample, PoseObservationType.MULTI_TAG, AMBIGUITY_THRESHOLD + 0.1));
    }

    assertEquals(50, calibrator.finish().get(0).orElseThrow().sampleCount());
  }

  @Test
  void aCameraWithOnlyAmbiguousObservationsHasNoResult() {
    CameraTransformCalibrator calibrator = new CameraTransformCalibrator(1);
    calibrator.start();
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 20, new Random(6))) {
      calibrator.addObservation(
          0, observation(sample, PoseObservationType.SINGLE_TAG, AMBIGUITY_THRESHOLD + 0.1));
    }

    assertEquals(List.of(Optional.empty()), calibrator.finish());
  }

  @Test
  void startingAgainDiscardsThePreviousRunsSamples() {
    CameraTransformCalibrator calibrator = new CameraTransformCalibrator(1);
    Random random = new Random(7);
    // the first run, before the camera's mount was adjusted 5 cm up
    calibrator.start();
    Transform3d beforeAdjusting =
        TRUE_TRANSFORM.plus(new Transform3d(0.0, 0.0, -0.05, new Rotation3d()));
    for (Transform3d sample : noisySamples(beforeAdjusting, 30, random)) {
      calibrator.addObservation(0, observation(sample, PoseObservationType.MULTI_TAG, 0.0));
    }
    calibrator.finish();

    calibrator.start();
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 40, random)) {
      calibrator.addObservation(0, observation(sample, PoseObservationType.MULTI_TAG, 0.0));
    }
    Result result = calibrator.finish().get(0).orElseThrow();

    assertEquals(40, result.sampleCount());
    assertNear(TRUE_TRANSFORM, result.average());
  }

  @Test
  void aCameraWithoutACalibrationPoseIsSkipped() {
    CameraTransformCalibrator calibrator = new CameraTransformCalibrator(2);
    calibrator.start();
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 30, new Random(9))) {
      PoseObservation observation = observation(sample, PoseObservationType.MULTI_TAG, 0.0);
      calibrator.addObservation(0, observation);
      // the back camera's config has no calibration pose, so its observations are ignored
      assertDoesNotThrow(() -> calibrator.addObservation(1, observation));
    }
    List<Optional<Result>> results = calibrator.finish();

    assertNear(TRUE_TRANSFORM, results.get(0).orElseThrow().average());
    assertEquals(Optional.empty(), results.get(1));
  }

  @Test
  void observationsArentCollectedBeforeStarting() {
    CameraTransformCalibrator calibrator = new CameraTransformCalibrator(1);
    for (Transform3d sample : noisySamples(TRUE_TRANSFORM, 20, new Random(8))) {
      calibrator.addObservation(0, observation(sample, PoseObservationType.MULTI_TAG, 0.0));
    }

    assertEquals(List.of(Optional.empty()), calibrator.finish());
  }
}
