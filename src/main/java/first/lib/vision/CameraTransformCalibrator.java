package first.lib.vision;

import static first.lib.vision.VisionConstants.*;

import first.lib.RobotConfig;
import first.lib.vision.VisionIO.PoseObservation;
import first.lib.vision.VisionIO.PoseObservationType;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.util.Alert;

/**
 * Determines each camera's robot-to-camera transform empirically by averaging many observations
 * while the robot is stationary at a known pose.
 *
 * <p>Each camera's known robot pose is its {@link
 * RobotConfig.CameraConfig#poseForRobotToCameraTransformCalibration()}. Each observation of the
 * camera's pose yields a sample of the robot-to-camera transform (the camera's pose relative to the
 * robot's known pose). When collection finishes, for each camera:
 *
 * <ol>
 *   <li>Single-tag observations whose ambiguity exceeds the threshold used for pose estimation are
 *       discarded, since the camera may flip between the two possible poses for a single tag.
 *   <li>Outliers are discarded: samples whose translation is more than a threshold from the median
 *       translation, or whose rotation differs by more than a threshold from the sample closest to
 *       all of the others (the medoid).
 *   <li>The remaining samples are averaged. Translations are averaged component by component.
 *       Rotations are averaged as quaternions (each first flipped to the same hemisphere as the
 *       medoid), which, unlike averaging roll, pitch, and yaw, is unaffected by angles wrapping
 *       around at +/-180 degrees.
 * </ol>
 *
 * <p>The average transform, the number of samples used and discarded, the standard deviation of the
 * samples, and the change from the camera's configured transform are logged and printed to the
 * console. The printed transform can be pasted into the robot's config.
 *
 * <p>A camera whose config has no calibration pose isn't calibrated; when collection starts, an
 * alert names each such camera.
 *
 * <p>Averaging removes noise, not bias. Errors in placing the robot at the calibration pose, in the
 * AprilTag layout, or in the camera's intrinsic calibration are not removed. To reduce the effect
 * of placement errors, calibrate at a few different known poses and average the results.
 */
public class CameraTransformCalibrator {

  // names the cameras that aren't calibrated because their configs have no calibration pose;
  // static,
  // since an alert's id must be unique
  private static final Alert noCalibrationPoseAlert =
      new Alert("cameraCalibrationNoPose", "", Alert.Level.MEDIUM);

  private final List<List<Transform3d>> samples;
  private final int[] ambiguousCounts;
  private boolean collecting = false;

  /**
   * Creates a calibrator for the specified number of cameras.
   *
   * @param cameraCount the number of cameras
   */
  public CameraTransformCalibrator(int cameraCount) {
    samples = new ArrayList<>(cameraCount);
    for (int i = 0; i < cameraCount; i++) {
      samples.add(new ArrayList<>());
    }
    ambiguousCounts = new int[cameraCount];
  }

  /** Discards any previous samples and starts collecting. */
  public void start() {
    for (List<Transform3d> cameraSamples : samples) {
      cameraSamples.clear();
    }
    Arrays.fill(ambiguousCounts, 0);
    collecting = true;
    System.out.println("Calibrating camera transforms; keep the robot stationary...");

    List<String> skipped = new ArrayList<>();
    for (int cameraIndex = 0; cameraIndex < samples.size(); cameraIndex++) {
      if (calibrationPose(cameraIndex) == null) {
        skipped.add(RobotConfig.getInstance().getCameraConfigs()[cameraIndex].location());
      }
    }
    if (!skipped.isEmpty()) {
      String text =
          "Not calibrating the transform of camera(s) "
              + String.join(", ", skipped)
              + ": no poseForRobotToCameraTransformCalibration in the robot's config";
      noCalibrationPoseAlert.setText(text);
      System.out.println(text);
    }
    noCalibrationPoseAlert.set(!skipped.isEmpty());
  }

  /**
   * Returns the robot's known pose for calibrating the specified camera's transform.
   *
   * @param cameraIndex the index of the camera
   * @return the pose, or null if the camera's config doesn't specify one
   */
  private static Pose3d calibrationPose(int cameraIndex) {
    return RobotConfig.getInstance()
        .getCameraConfigs()[cameraIndex]
        .poseForRobotToCameraTransformCalibration();
  }

  /** Stops collecting without reporting. */
  public void stop() {
    collecting = false;
  }

  /**
   * Returns whether samples are being collected.
   *
   * @return true if samples are being collected
   */
  public boolean isCollecting() {
    return collecting;
  }

  /**
   * Adds a sample from the specified observation if samples are being collected. An observation
   * from a camera without a calibration pose is ignored.
   *
   * @param cameraIndex the index of the camera
   * @param observation the camera's pose observation
   */
  public void addObservation(int cameraIndex, PoseObservation observation) {
    Pose3d robotPose = calibrationPose(cameraIndex);
    if (!collecting || robotPose == null) {
      return;
    }
    if (observation.type() == PoseObservationType.SINGLE_TAG
        && observation.averageAmbiguity() > AMBIGUITY_THRESHOLD) {
      ambiguousCounts[cameraIndex]++;
      return;
    }
    samples.get(cameraIndex).add(observation.cameraPose().minus(robotPose));
  }

  /**
   * Stops collecting, and logs and prints the calibrated transform for each camera.
   *
   * @return each camera's result, in the order of the robot's camera configs; empty for a camera
   *     with no usable observations, or without a calibration pose
   */
  public List<Optional<Result>> finish() {
    collecting = false;
    List<Optional<Result>> results = new ArrayList<>(samples.size());
    for (int cameraIndex = 0; cameraIndex < samples.size(); cameraIndex++) {
      results.add(report(cameraIndex));
    }
    return results;
  }

  /** Logs and prints the specified camera's result, and returns it. */
  private Optional<Result> report(int cameraIndex) {
    RobotConfig.CameraConfig cameraConfig =
        RobotConfig.getInstance().getCameraConfigs()[cameraIndex];
    String location = cameraConfig.location();
    String logPrefix = VisionConstants.SUBSYSTEM_NAME + "/" + location + "/Calibration/";
    List<Transform3d> cameraSamples = samples.get(cameraIndex);

    if (calibrationPose(cameraIndex) == null) {
      System.out.printf(
          "Camera %s: not calibrated, since its config has no calibration pose%n", location);
      Logger.recordOutput(logPrefix + "SampleCount", 0);
      return Optional.empty();
    }
    if (cameraSamples.isEmpty()) {
      System.out.printf(
          "Camera %s: no usable observations (%d ambiguous single-tag observations discarded)%n",
          location, ambiguousCounts[cameraIndex]);
      Logger.recordOutput(logPrefix + "SampleCount", 0);
      return Optional.empty();
    }

    Result result = average(cameraSamples);
    Transform3d average = result.average();
    Quaternion averageQuaternion = average.getRotation().getQuaternion();
    int n = result.sampleCount();
    int outlierCount = result.outlierCount();
    double[] translationStdDevs = result.translationStdDevsMeters();
    double[] rotationStdDevsDegrees = result.rotationStdDevsDegrees();

    Transform3d configured = cameraConfig.robotToCameraTransform();
    double translationChangeMeters =
        average.getTranslation().getDistance(configured.getTranslation());
    double rotationChangeDegrees =
        Math.toDegrees(angleBetween(average.getRotation(), configured.getRotation()));

    Logger.recordOutput(logPrefix + "RobotToCameraTransform", average);
    Logger.recordOutput(logPrefix + "SampleCount", n);
    Logger.recordOutput(logPrefix + "OutlierCount", outlierCount);
    Logger.recordOutput(logPrefix + "AmbiguousCount", ambiguousCounts[cameraIndex]);
    Logger.recordOutput(logPrefix + "TranslationStdDevsMeters", translationStdDevs);
    Logger.recordOutput(logPrefix + "RotationStdDevsDegrees", rotationStdDevsDegrees);
    Logger.recordOutput(logPrefix + "TranslationChangeMeters", translationChangeMeters);
    Logger.recordOutput(logPrefix + "RotationChangeDegrees", rotationChangeDegrees);

    Rotation3d rotation = average.getRotation();
    System.out.printf(
        "Camera %s: %d samples (%d outliers and %d ambiguous single-tag observations discarded)%n"
            + "  std dev: x %.1f mm, y %.1f mm, z %.1f mm, roll %.2f deg, pitch %.2f deg,"
            + " yaw %.2f deg%n"
            + "  change from configured transform: %.1f mm, %.2f deg%n"
            + "  // roll %.2f deg, pitch %.2f deg, yaw %.2f deg%n"
            + "  new Transform3d(%n"
            + "      new Translation3d(%.4f, %.4f, %.4f),%n"
            + "      new Rotation3d(new Quaternion(%.4f, %.4f, %.4f, %.4f)))%n",
        location,
        n,
        outlierCount,
        ambiguousCounts[cameraIndex],
        translationStdDevs[0] * 1000.0,
        translationStdDevs[1] * 1000.0,
        translationStdDevs[2] * 1000.0,
        rotationStdDevsDegrees[0],
        rotationStdDevsDegrees[1],
        rotationStdDevsDegrees[2],
        translationChangeMeters * 1000.0,
        rotationChangeDegrees,
        Math.toDegrees(rotation.getX()),
        Math.toDegrees(rotation.getY()),
        Math.toDegrees(rotation.getZ()),
        average.getX(),
        average.getY(),
        average.getZ(),
        averageQuaternion.getW(),
        averageQuaternion.getX(),
        averageQuaternion.getY(),
        averageQuaternion.getZ());
    return Optional.of(result);
  }

  /**
   * The result of averaging a camera's samples.
   *
   * @param average the average transform; its rotation's quaternion has a non-negative W
   * @param sampleCount the number of samples averaged
   * @param outlierCount the number of samples discarded as outliers
   * @param translationStdDevsMeters the standard deviations of x, y, and z about the average
   * @param rotationStdDevsDegrees the standard deviations of roll, pitch, and yaw about the average
   */
  public record Result(
      Transform3d average,
      int sampleCount,
      int outlierCount,
      double[] translationStdDevsMeters,
      double[] rotationStdDevsDegrees) {}

  /**
   * Discards outlying samples and averages the rest, as described in this class's documentation.
   *
   * @param samples the samples, which must not be empty
   * @return the result
   */
  static Result average(List<Transform3d> samples) {
    // discard outliers relative to the median translation and the medoid rotation
    Translation3d medianTranslation = medianTranslation(samples);
    Rotation3d medoidRotation = medoidRotation(samples);
    List<Transform3d> inliers = new ArrayList<>();
    for (Transform3d sample : samples) {
      double translationError = sample.getTranslation().getDistance(medianTranslation);
      double rotationErrorDegrees =
          Math.toDegrees(angleBetween(sample.getRotation(), medoidRotation));
      if (translationError <= CAMERA_CALIBRATION_MAX_TRANSLATION_OUTLIER_METERS
          && rotationErrorDegrees <= CAMERA_CALIBRATION_MAX_ROTATION_OUTLIER_DEGREES) {
        inliers.add(sample);
      }
    }
    int outlierCount = samples.size() - inliers.size();

    // average the translations component by component and the rotations as quaternions
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double qw = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    Quaternion reference = medoidRotation.getQuaternion();
    for (Transform3d sample : inliers) {
      x += sample.getX();
      y += sample.getY();
      z += sample.getZ();
      Quaternion q = sample.getRotation().getQuaternion();
      // q and -q are the same rotation; use the one in the same hemisphere as the reference
      double sign = q.dot(reference) < 0.0 ? -1.0 : 1.0;
      qw += sign * q.getW();
      qx += sign * q.getX();
      qy += sign * q.getY();
      qz += sign * q.getZ();
    }
    int n = inliers.size();
    Quaternion averageQuaternion = new Quaternion(qw / n, qx / n, qy / n, qz / n).normalize();
    if (averageQuaternion.getW() < 0.0) {
      averageQuaternion = averageQuaternion.times(-1.0);
    }
    Transform3d average =
        new Transform3d(new Translation3d(x / n, y / n, z / n), new Rotation3d(averageQuaternion));

    // standard deviations of the inliers about the average
    double[] translationStdDevs = new double[3];
    double[] rotationStdDevsDegrees = new double[3];
    for (Transform3d sample : inliers) {
      translationStdDevs[0] += Math.pow(sample.getX() - average.getX(), 2);
      translationStdDevs[1] += Math.pow(sample.getY() - average.getY(), 2);
      translationStdDevs[2] += Math.pow(sample.getZ() - average.getZ(), 2);
      Rotation3d difference = sample.getRotation().relativeTo(average.getRotation());
      rotationStdDevsDegrees[0] += Math.pow(Math.toDegrees(difference.getX()), 2);
      rotationStdDevsDegrees[1] += Math.pow(Math.toDegrees(difference.getY()), 2);
      rotationStdDevsDegrees[2] += Math.pow(Math.toDegrees(difference.getZ()), 2);
    }
    for (int i = 0; i < 3; i++) {
      translationStdDevs[i] = Math.sqrt(translationStdDevs[i] / n);
      rotationStdDevsDegrees[i] = Math.sqrt(rotationStdDevsDegrees[i] / n);
    }

    return new Result(average, n, outlierCount, translationStdDevs, rotationStdDevsDegrees);
  }

  /** Returns the component-by-component median of the samples' translations. */
  private static Translation3d medianTranslation(List<Transform3d> samples) {
    return new Translation3d(
        median(samples.stream().mapToDouble(Transform3d::getX).toArray()),
        median(samples.stream().mapToDouble(Transform3d::getY).toArray()),
        median(samples.stream().mapToDouble(Transform3d::getZ).toArray()));
  }

  /** Returns the rotation of the sample with the smallest total angle to all of the others. */
  private static Rotation3d medoidRotation(List<Transform3d> samples) {
    Rotation3d medoid = samples.get(0).getRotation();
    double smallestTotal = Double.MAX_VALUE;
    for (Transform3d candidate : samples) {
      double total = 0.0;
      for (Transform3d other : samples) {
        total += angleBetween(candidate.getRotation(), other.getRotation());
      }
      if (total < smallestTotal) {
        smallestTotal = total;
        medoid = candidate.getRotation();
      }
    }
    return medoid;
  }

  /**
   * Returns the angle between two rotations. A quaternion and its negation represent the same
   * rotation; so, the angle is computed from the absolute value of the relative rotation's W
   * component, which makes it the smaller of the two possible angles.
   */
  private static double angleBetween(Rotation3d a, Rotation3d b) {
    double w = Math.abs(a.relativeTo(b).getQuaternion().getW());
    return 2.0 * Math.acos(Math.min(1.0, w));
  }

  private static double median(double[] values) {
    double[] sorted = values.clone();
    Arrays.sort(sorted);
    int middle = sorted.length / 2;
    return sorted.length % 2 == 1 ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2.0;
  }
}
