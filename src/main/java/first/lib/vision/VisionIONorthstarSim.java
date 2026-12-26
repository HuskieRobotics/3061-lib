package first.lib.vision;

import first.lib.RobotConfig;
import first.lib.util.FieldConstants;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import java.util.function.Supplier;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.networktables.TimestampedDoubleArray;
import org.wpilib.system.Timer;

/**
 * Simulated implementation of the VisionIO interface for a camera connected to a Northstar
 * coprocessor. Instead of reading the AprilTag frames that Northstar publishes to NetworkTables, it
 * generates the frames that Northstar would publish, based on the robot's true pose, with noise
 * added for realism. VisionIONorthstar then processes these frames exactly as it does on the robot,
 * including choosing between the two poses that fit a single tag.
 *
 * <p>The simulated camera:
 *
 * <ul>
 *   <li>detects the tags whose four corners are all within its image, that are within a maximum
 *       distance, and that it views at no more than a maximum angle from straight on; field
 *       elements don't block its view
 *   <li>captures frames at a regular rate (lowered by setThrottleFps) on its own clock, delivers
 *       each one after a random latency, and occasionally drops one
 *   <li>adds noise to the camera pose that grows with the distance to the tags, shrinks with the
 *       number of tags, and grows with how fast the camera is moving; each frame's reprojection
 *       error is proportional to how noisy it is, so the reprojection error indicates how much to
 *       trust the frame, as it does on the robot; the reprojection error is also larger while the
 *       camera is moving, so single-tag poses are more often rejected for ambiguity, as on the
 *       robot
 *   <li>occasionally reports a pose that is far off
 *   <li>when it detects a single tag, also reports the mirrored pose that fits the tag's corners
 *       nearly as well, with a reprojection error that grows the more the tag is turned away from
 *       the camera and the closer the tag is; a distant tag viewed straight on is ambiguous, as it
 *       is on the robot
 * </ul>
 *
 * <p>The frames omit the angles to each tag's corners, which VisionIONorthstar doesn't use.
 *
 * <p>The supplied pose must be the robot's true pose. In simulation, the pose from the wheels and
 * the gyro alone (i.e., SwerveDrivetrain::getOdometryPose) is the true pose. The estimated pose is
 * not, since vision corrects it; if the simulated camera used it, the camera's noise would feed
 * back into its own observations.
 */
public class VisionIONorthstarSim extends VisionIONorthstar {

  /**
   * The parameters that determine how a simulated Northstar camera behaves. To change only some of
   * them, start from the defaults: {@code SimParameters.DEFAULT.toBuilder().fps(30.0).build()}.
   *
   * @param horizontalFovDegrees the camera's horizontal field of view
   * @param fps the rate at which the camera captures and processes frames
   * @param latencyMeanSecs the mean time from when a frame is captured until the robot receives it
   * @param latencyStdDevSecs the standard deviation of the latency
   * @param droppedFrameProbability the probability that a frame is dropped
   * @param translationStdDevCoefficient multiplied by the square of the average distance to the
   *     tags and divided by the number of tags, the standard deviation, in meters, of the noise
   *     added to each axis of the camera's position while the camera is still
   * @param rotationStdDevCoefficient multiplied by the average distance to the tags and divided by
   *     the number of tags, the standard deviation, in radians, of the noise added to each axis of
   *     the camera's rotation while the camera is still
   * @param noiseIncreasePerMetersPerSecond how much the noise grows for each meter per second that
   *     the camera moves, as a fraction of the noise while the camera is still (e.g., with 0.4, the
   *     noise at 2 m/s is 1.8 times the noise while still)
   * @param singleTagReprojectionErrorPixels the median reprojection error of each of the two camera
   *     poses solved from a single tag while the camera is still; VisionIONorthstar stores the
   *     chosen pose's error in the observation's averageAmbiguity field
   * @param multiTagReprojectionErrorPixels the median reprojection error of a camera pose solved
   *     from multiple tags while the camera is still
   * @param movingReprojectionErrorPixels the additional reprojection error while the camera is
   *     moving, which is combined with the reprojection error while still as the square root of the
   *     sum of their squares
   * @param outlierProbability the probability that a frame's pose is far off
   * @param maxTagDistanceMeters the maximum distance at which a tag is detected
   * @param maxTagViewingAngleDegrees the maximum angle from straight on at which a tag is detected
   */
  public record SimParameters(
      double horizontalFovDegrees,
      double fps,
      double latencyMeanSecs,
      double latencyStdDevSecs,
      double droppedFrameProbability,
      double translationStdDevCoefficient,
      double rotationStdDevCoefficient,
      double noiseIncreasePerMetersPerSecond,
      double singleTagReprojectionErrorPixels,
      double multiTagReprojectionErrorPixels,
      double movingReprojectionErrorPixels,
      double outlierProbability,
      double maxTagDistanceMeters,
      double maxTagViewingAngleDegrees) {

    /**
     * The defaults. Unless noted otherwise, they were measured from a match log (Roboteer Rumble
     * 2026, E6).
     */
    public static final SimParameters DEFAULT =
        SimParameters.builder()
            // the Basler cameras calibrate to a focal length of about 1235 pixels, which, for the
            // 1800-pixel-wide images in the camera configurations, is about 72 degrees
            .horizontalFovDegrees(72.0)
            .fps(50.0)
            // the robot processes a frame at its next iteration, so the latency that it reports is
            // longer (about 41 ms on average)
            .latencyMeanSecs(0.031)
            .latencyStdDevSecs(0.009)
            .droppedFrameProbability(0.05)
            // The noise was measured from how much each camera's pose changed between consecutive
            // frames that saw the same tags, less how far the camera moved between them. (While
            // driving, the robot's estimated pose is off by more than the noise, so comparing the
            // camera poses to it overstates the noise.)
            .translationStdDevCoefficient(0.007)
            .rotationStdDevCoefficient(0.009)
            .noiseIncreasePerMetersPerSecond(0.4)
            // For a single tag, Northstar reports the reprojection error of each of the two poses
            // that fit the tag, and VisionIONorthstar stores the chosen pose's error in the
            // observation's averageAmbiguity field. With these values, as in the match log, the
            // ambiguity of about 14% of single-tag poses while driving, and of about 1% while
            // still, is at least AMBIGUITY_THRESHOLD, which Vision rejects.
            .singleTagReprojectionErrorPixels(0.15)
            .multiTagReprojectionErrorPixels(0.65)
            .movingReprojectionErrorPixels(0.4)
            // about 1% of the multi-tag poses while driving were off by more than half a meter when
            // the poses just before and after weren't
            .outlierProbability(0.01)
            .maxTagDistanceMeters(8.0)
            // an estimate
            .maxTagViewingAngleDegrees(75.0)
            .build();

    /**
     * Returns a builder for a {@link SimParameters}. A component that isn't set is 0, or null for
     * an object.
     *
     * @return a new builder
     */
    public static SimParametersBuilder builder() {
      return new SimParametersBuilder();
    }

    /**
     * Returns a builder that starts with this {@link SimParameters}'s components, to change only
     * some of them.
     *
     * @return a new builder with this instance's components
     */
    public SimParametersBuilder toBuilder() {
      return new SimParametersBuilder()
          .horizontalFovDegrees(horizontalFovDegrees)
          .fps(fps)
          .latencyMeanSecs(latencyMeanSecs)
          .latencyStdDevSecs(latencyStdDevSecs)
          .droppedFrameProbability(droppedFrameProbability)
          .translationStdDevCoefficient(translationStdDevCoefficient)
          .rotationStdDevCoefficient(rotationStdDevCoefficient)
          .noiseIncreasePerMetersPerSecond(noiseIncreasePerMetersPerSecond)
          .singleTagReprojectionErrorPixels(singleTagReprojectionErrorPixels)
          .multiTagReprojectionErrorPixels(multiTagReprojectionErrorPixels)
          .movingReprojectionErrorPixels(movingReprojectionErrorPixels)
          .outlierProbability(outlierProbability)
          .maxTagDistanceMeters(maxTagDistanceMeters)
          .maxTagViewingAngleDegrees(maxTagViewingAngleDegrees);
    }

    /**
     * Builds a {@link SimParameters}. Each method sets the component of the same name and returns
     * the builder. (This is written out rather than generated by Lombok's @Builder: the Eclipse
     * compiler that VS Code uses generates invalid bytecode for Lombok's constructors at Java 25,
     * which crashes the robot program when it is simulated from VS Code.)
     */
    public static final class SimParametersBuilder {
      private double horizontalFovDegrees;
      private double fps;
      private double latencyMeanSecs;
      private double latencyStdDevSecs;
      private double droppedFrameProbability;
      private double translationStdDevCoefficient;
      private double rotationStdDevCoefficient;
      private double noiseIncreasePerMetersPerSecond;
      private double singleTagReprojectionErrorPixels;
      private double multiTagReprojectionErrorPixels;
      private double movingReprojectionErrorPixels;
      private double outlierProbability;
      private double maxTagDistanceMeters;
      private double maxTagViewingAngleDegrees;

      private SimParametersBuilder() {}

      public SimParametersBuilder horizontalFovDegrees(double horizontalFovDegrees) {
        this.horizontalFovDegrees = horizontalFovDegrees;
        return this;
      }

      public SimParametersBuilder fps(double fps) {
        this.fps = fps;
        return this;
      }

      public SimParametersBuilder latencyMeanSecs(double latencyMeanSecs) {
        this.latencyMeanSecs = latencyMeanSecs;
        return this;
      }

      public SimParametersBuilder latencyStdDevSecs(double latencyStdDevSecs) {
        this.latencyStdDevSecs = latencyStdDevSecs;
        return this;
      }

      public SimParametersBuilder droppedFrameProbability(double droppedFrameProbability) {
        this.droppedFrameProbability = droppedFrameProbability;
        return this;
      }

      public SimParametersBuilder translationStdDevCoefficient(
          double translationStdDevCoefficient) {
        this.translationStdDevCoefficient = translationStdDevCoefficient;
        return this;
      }

      public SimParametersBuilder rotationStdDevCoefficient(double rotationStdDevCoefficient) {
        this.rotationStdDevCoefficient = rotationStdDevCoefficient;
        return this;
      }

      public SimParametersBuilder noiseIncreasePerMetersPerSecond(
          double noiseIncreasePerMetersPerSecond) {
        this.noiseIncreasePerMetersPerSecond = noiseIncreasePerMetersPerSecond;
        return this;
      }

      public SimParametersBuilder singleTagReprojectionErrorPixels(
          double singleTagReprojectionErrorPixels) {
        this.singleTagReprojectionErrorPixels = singleTagReprojectionErrorPixels;
        return this;
      }

      public SimParametersBuilder multiTagReprojectionErrorPixels(
          double multiTagReprojectionErrorPixels) {
        this.multiTagReprojectionErrorPixels = multiTagReprojectionErrorPixels;
        return this;
      }

      public SimParametersBuilder movingReprojectionErrorPixels(
          double movingReprojectionErrorPixels) {
        this.movingReprojectionErrorPixels = movingReprojectionErrorPixels;
        return this;
      }

      public SimParametersBuilder outlierProbability(double outlierProbability) {
        this.outlierProbability = outlierProbability;
        return this;
      }

      public SimParametersBuilder maxTagDistanceMeters(double maxTagDistanceMeters) {
        this.maxTagDistanceMeters = maxTagDistanceMeters;
        return this;
      }

      public SimParametersBuilder maxTagViewingAngleDegrees(double maxTagViewingAngleDegrees) {
        this.maxTagViewingAngleDegrees = maxTagViewingAngleDegrees;
        return this;
      }

      public SimParameters build() {
        return new SimParameters(
            horizontalFovDegrees,
            fps,
            latencyMeanSecs,
            latencyStdDevSecs,
            droppedFrameProbability,
            translationStdDevCoefficient,
            rotationStdDevCoefficient,
            noiseIncreasePerMetersPerSecond,
            singleTagReprojectionErrorPixels,
            multiTagReprojectionErrorPixels,
            movingReprojectionErrorPixels,
            outlierProbability,
            maxTagDistanceMeters,
            maxTagViewingAngleDegrees);
      }
    }
  }

  // the image size to assume if the camera's configuration doesn't specify one
  private static final int DEFAULT_IMAGE_WIDTH = 1920;
  private static final int DEFAULT_IMAGE_HEIGHT = 1200;

  // How noisy each frame is varies from frame to frame: it is drawn from a log-normal distribution
  // with this standard deviation, which, with the other reprojection error parameters, best matches
  // the distribution of the reprojection errors and ambiguities in the match log.
  private static final double NOISE_SCALE_LOG_STD_DEV = 0.4;

  // the reprojection error reaches its moving level once the camera moves this fast
  private static final double MOVING_SPEED_MPS = 0.5;

  // the interval over which the camera's speed is measured
  private static final double CAMERA_SPEED_INTERVAL_SECS = 0.05;

  // the standard deviation of the time between frames (measured from the match log); because of it,
  // the time at which frames are captured drifts relative to the robot's iterations, as on the
  // robot
  private static final double CAPTURE_INTERVAL_STD_DEV_SECS = 0.0004;

  // the reprojection errors of the two poses that fit a single tag vary independently by this
  // fraction, so that the incorrect pose occasionally fits better when the two are hard to tell
  // apart
  private static final double REPROJECTION_ERROR_VARIATION = 0.25;

  // the standard deviation of the error in an outlier's position and rotation (in the match log,
  // the poses that were far off were typically off by 0.5 to 1.5 meters)
  private static final double OUTLIER_TRANSLATION_STD_DEV_METERS = 0.5;
  private static final double OUTLIER_ROTATION_STD_DEV_RADIANS = Math.toRadians(10.0);

  // the minimum time from when a frame is captured until the robot receives it
  private static final double MIN_LATENCY_SECS = 0.005;

  // A change in the true pose between iterations that is larger than this is assumed to be due to
  // the pose being reset (e.g., at the start of an autonomous routine), which, in simulation, moves
  // the robot. A robot can't move this far in one iteration.
  private static final double POSE_RESET_TRANSLATION_METERS = 0.5;
  private static final double POSE_RESET_ROTATION_RADIANS = Math.toRadians(30.0);

  // how long to keep the robot's true poses so that frames can be captured between iterations
  private static final double POSE_HISTORY_SECS = 1.0;

  // the frames are captured at a regular rate; if the simulation falls this far behind (e.g., while
  // paused), capturing restarts from the current time rather than catching up
  private static final double MAX_CAPTURE_CATCH_UP_SECS = 0.5;

  private record PendingFrame(double captureTime, double arrivalTime, double[] values) {}

  private final Supplier<Pose2d> poseSupplier;
  private final Transform3d robotToCamera;
  private final List<FieldTag> tags;
  private final SimParameters parameters;
  private final Random random;

  private final double imageWidth;
  private final double imageHeight;
  private final double focalLengthPixels;

  private final TimeInterpolatableBuffer<Pose2d> poseHistory =
      TimeInterpolatableBuffer.createBuffer(POSE_HISTORY_SECS);
  private Pose2d lastPose = null;
  private final Deque<PendingFrame> pendingFrames = new ArrayDeque<>();
  private double nextCaptureTime = -1.0;
  private double lastArrivalTime = 0.0;
  private double throttleFps = -1.0;

  /**
   * Creates a new simulated Northstar camera with the default parameters.
   *
   * @param layoutType the AprilTag field layout
   * @param camera the configuration of the camera
   * @param poseSupplier supplies the robot's true pose (refer to the class's description)
   */
  public VisionIONorthstarSim(
      FieldConstants.AprilTagLayoutType layoutType,
      RobotConfig.CameraConfig camera,
      Supplier<Pose2d> poseSupplier) {
    this(layoutType, camera, poseSupplier, SimParameters.DEFAULT);
  }

  /**
   * Creates a new simulated Northstar camera.
   *
   * @param layoutType the AprilTag field layout
   * @param camera the configuration of the camera
   * @param poseSupplier supplies the robot's true pose (refer to the class's description)
   * @param parameters the parameters that determine how the simulated camera behaves
   */
  public VisionIONorthstarSim(
      FieldConstants.AprilTagLayoutType layoutType,
      RobotConfig.CameraConfig camera,
      Supplier<Pose2d> poseSupplier,
      SimParameters parameters) {
    this(layoutType, camera, poseSupplier, parameters, new Random());
  }

  /**
   * Creates a new simulated Northstar camera that draws its noise from the specified random number
   * generator. Tests seed the generator so that their results are repeatable.
   */
  VisionIONorthstarSim(
      FieldConstants.AprilTagLayoutType layoutType,
      RobotConfig.CameraConfig camera,
      Supplier<Pose2d> poseSupplier,
      SimParameters parameters,
      Random random) {
    super(layoutType, camera);

    this.poseSupplier = poseSupplier;
    this.robotToCamera = camera.robotToCameraTransform();
    this.tags = layoutType.getLayout().getTags();
    this.parameters = parameters;
    this.random = random;

    this.imageWidth = camera.width() > 0 ? camera.width() : DEFAULT_IMAGE_WIDTH;
    this.imageHeight = camera.height() > 0 ? camera.height() : DEFAULT_IMAGE_HEIGHT;
    this.focalLengthPixels =
        (this.imageWidth / 2.0) / Math.tan(Math.toRadians(parameters.horizontalFovDegrees()) / 2.0);
  }

  @Override
  protected void startTimeSyncServer() {
    // the simulated camera's frames are stamped with the robot's time, so there's nothing to sync
  }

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
    double now = Timer.getTimestamp();
    updatePoseHistory(now, poseSupplier.get());
    captureFrames(now);
    return receiveFrames(now);
  }

  @Override
  protected long getAprilTagFps() {
    return Math.round(getFps());
  }

  @Override
  protected double[] getPowerMetrics() {
    // no power draw and nominal thermal pressure
    return new double[] {0.0, 0.0, 0.0, 0.0};
  }

  @Override
  public void setThrottleFps(double fps) {
    super.setThrottleFps(fps);
    this.throttleFps = fps;
  }

  private double getFps() {
    // as in Northstar, a negative throttle means that the frame rate isn't throttled
    return this.throttleFps > 0.0 ? Math.min(this.throttleFps, parameters.fps()) : parameters.fps();
  }

  private void updatePoseHistory(double now, Pose2d pose) {
    if (this.lastPose != null) {
      var change = pose.minus(this.lastPose);
      if (change.getTranslation().getNorm() > POSE_RESET_TRANSLATION_METERS
          || Math.abs(change.getRotation().getRadians()) > POSE_RESET_ROTATION_RADIANS) {
        // The pose was reset, which moved the robot. Frames captured before the reset would place
        // the robot where it used to be, and interpolating across the reset would place it where it
        // never was, so discard them and start capturing again.
        this.poseHistory.clear();
        this.pendingFrames.clear();
        restartCapturing(now);
      }
    }
    this.poseHistory.addSample(now, pose);
    this.lastPose = pose;
  }

  private void captureFrames(double now) {
    if (getFps() <= 0.0) {
      return;
    }
    if (this.nextCaptureTime < 0.0 || this.nextCaptureTime < now - MAX_CAPTURE_CATCH_UP_SECS) {
      restartCapturing(now);
    }

    // capture each frame based on where the robot was at the time, which is between iterations
    while (this.nextCaptureTime <= now) {
      captureFrame(this.nextCaptureTime);
      this.nextCaptureTime +=
          Math.max(0.0, 1.0 / getFps() + CAPTURE_INTERVAL_STD_DEV_SECS * random.nextGaussian());
    }
  }

  private void restartCapturing(double now) {
    // the camera's clock isn't synchronized with the robot's iterations
    this.nextCaptureTime = now + random.nextDouble() / getFps();
  }

  private void captureFrame(double captureTime) {
    if (random.nextDouble() < parameters.droppedFrameProbability()) {
      return;
    }

    Optional<Pose2d> pose = this.poseHistory.getSample(captureTime);
    if (pose.isEmpty()) {
      return;
    }

    double latency =
        Math.max(
            MIN_LATENCY_SECS,
            parameters.latencyMeanSecs() + parameters.latencyStdDevSecs() * random.nextGaussian());
    // frames are received in the order in which they were captured
    double arrivalTime = Math.max(captureTime + latency, this.lastArrivalTime);
    this.lastArrivalTime = arrivalTime;

    this.pendingFrames.addLast(
        new PendingFrame(
            captureTime, arrivalTime, generateFrame(pose.get(), getCameraSpeed(captureTime))));
  }

  /**
   * Returns how fast the camera was moving at the specified time, including due to the robot
   * rotating.
   */
  private double getCameraSpeed(double time) {
    Optional<Pose2d> pose = this.poseHistory.getSample(time);
    Optional<Pose2d> earlierPose = this.poseHistory.getSample(time - CAMERA_SPEED_INTERVAL_SECS);
    if (pose.isEmpty() || earlierPose.isEmpty()) {
      return 0.0;
    }
    Translation2d robotToCameraTranslation = this.robotToCamera.getTranslation().toTranslation2d();
    Translation2d cameraPosition =
        pose.get()
            .getTranslation()
            .plus(robotToCameraTranslation.rotateBy(pose.get().getRotation()));
    Translation2d earlierCameraPosition =
        earlierPose
            .get()
            .getTranslation()
            .plus(robotToCameraTranslation.rotateBy(earlierPose.get().getRotation()));
    return cameraPosition.getDistance(earlierCameraPosition) / CAMERA_SPEED_INTERVAL_SECS;
  }

  private TimestampedDoubleArray[] receiveFrames(double now) {
    List<TimestampedDoubleArray> frames = new ArrayList<>();
    while (!this.pendingFrames.isEmpty() && this.pendingFrames.peekFirst().arrivalTime() <= now) {
      PendingFrame frame = this.pendingFrames.removeFirst();
      // as with Northstar, a frame's timestamp is the time at which it was captured, in nanoseconds
      // like every NetworkTables timestamp
      long timestampNanos = Math.round(frame.captureTime() * NANOSECONDS_PER_SECOND);
      frames.add(new TimestampedDoubleArray(timestampNanos, timestampNanos, frame.values()));
    }

    // as with the NetworkTables subscriber, only the most recent frames are kept between reads
    return frames
        .subList(Math.max(0, frames.size() - FRAME_QUEUE_SIZE), frames.size())
        .toArray(new TimestampedDoubleArray[0]);
  }

  /**
   * Returns the AprilTag frame that Northstar would publish for an image captured while the robot
   * is at the specified pose. Refer to VisionIONorthstar.processAprilTagFrame for the frame's
   * layout.
   *
   * @param robotPose the robot's true pose when the image is captured
   * @param cameraSpeed how fast the camera is moving, in meters per second
   * @return the frame's values
   */
  double[] generateFrame(Pose2d robotPose, double cameraSpeed) {
    Pose3d cameraPose = new Pose3d(robotPose).plus(this.robotToCamera);

    List<FieldTag> visibleTags = new ArrayList<>();
    double totalDistance = 0.0;
    for (FieldTag tag : this.tags) {
      if (isTagVisible(cameraPose, tag.getPose())) {
        visibleTags.add(tag);
        totalDistance += cameraPose.getTranslation().getDistance(tag.getPose().getTranslation());
      }
    }

    // no camera poses and no tags
    if (visibleTags.isEmpty()) {
      return new double[] {0.0, 0.0};
    }

    int tagCount = visibleTags.size();
    double averageDistance = totalDistance / tagCount;

    // Both the noise added to the camera pose and the reprojection error scale with how noisy this
    // frame is. The reprojection error's scale has a median of 1 so that the parameters specify the
    // median reprojection error. The noise's scale has a root mean square of 1 so that the
    // coefficients specify the standard deviation of the noise.
    double errorScale = Math.exp(NOISE_SCALE_LOG_STD_DEV * random.nextGaussian());
    double noiseScale =
        errorScale
            * Math.exp(-NOISE_SCALE_LOG_STD_DEV * NOISE_SCALE_LOG_STD_DEV)
            * (1.0 + parameters.noiseIncreasePerMetersPerSecond() * cameraSpeed);
    double movingErrorPixels =
        parameters.movingReprojectionErrorPixels() * Math.min(1.0, cameraSpeed / MOVING_SPEED_MPS);
    Pose3d measuredCameraPose =
        addNoise(
            cameraPose,
            parameters.translationStdDevCoefficient()
                * noiseScale
                * averageDistance
                * averageDistance
                / tagCount,
            parameters.rotationStdDevCoefficient() * noiseScale * averageDistance / tagCount);
    if (random.nextDouble() < parameters.outlierProbability()) {
      measuredCameraPose =
          addNoise(
              measuredCameraPose,
              OUTLIER_TRANSLATION_STD_DEV_METERS,
              OUTLIER_ROTATION_STD_DEV_RADIANS);
    }
    List<Double> values = new ArrayList<>();
    if (tagCount > 1) {
      double error =
          sampleReprojectionError(
              Math.hypot(parameters.multiTagReprojectionErrorPixels(), movingErrorPixels),
              errorScale);
      values.add(1.0);
      addCameraPose(values, error, measuredCameraPose);
    } else {
      // A single tag's corners fit two camera poses; the one with the lower reprojection error is
      // first.
      Pose3d tagPose = visibleTags.get(0).getPose();
      Pose3d mirroredCameraPose = getMirroredCameraPose(measuredCameraPose, tagPose);
      double medianErrorPixels =
          Math.hypot(parameters.singleTagReprojectionErrorPixels(), movingErrorPixels);
      double error = sampleReprojectionError(medianErrorPixels, errorScale);
      double mirroredError =
          Math.hypot(
              sampleReprojectionError(medianErrorPixels, errorScale),
              getMirroredPoseErrorPixels(cameraPose, tagPose));
      values.add(2.0);
      if (error <= mirroredError) {
        addCameraPose(values, error, measuredCameraPose);
        addCameraPose(values, mirroredError, mirroredCameraPose);
      } else {
        addCameraPose(values, mirroredError, mirroredCameraPose);
        addCameraPose(values, error, measuredCameraPose);
      }
    }

    values.add((double) tagCount);
    for (FieldTag tag : visibleTags) {
      values.add((double) tag.getID());
    }

    return values.stream().mapToDouble(Double::doubleValue).toArray();
  }

  private boolean isTagVisible(Pose3d cameraPose, Pose3d tagPose) {
    if (cameraPose.getTranslation().getDistance(tagPose.getTranslation())
        > parameters.maxTagDistanceMeters()) {
      return false;
    }

    if (getViewingAngleRadians(cameraPose, tagPose)
        > Math.toRadians(parameters.maxTagViewingAngleDegrees())) {
      return false;
    }

    // project each corner onto the image; in the camera's frame, x is forward, y is left, and z is
    // up, while in the image, u is right and v is down
    Rotation3d fieldToCameraRotation = cameraPose.getRotation().inverse();
    for (Translation3d corner : getTagCorners(tagPose)) {
      Translation3d cornerInCamera =
          corner.minus(cameraPose.getTranslation()).rotateBy(fieldToCameraRotation);
      if (cornerInCamera.getX() <= 0.0) {
        return false;
      }
      double u =
          this.imageWidth / 2.0
              - this.focalLengthPixels * cornerInCamera.getY() / cornerInCamera.getX();
      double v =
          this.imageHeight / 2.0
              - this.focalLengthPixels * cornerInCamera.getZ() / cornerInCamera.getX();
      if (u < 0.0 || u > this.imageWidth || v < 0.0 || v > this.imageHeight) {
        return false;
      }
    }

    return true;
  }

  private static Translation3d[] getTagCorners(Pose3d tagPose) {
    double halfSize = FieldConstants.aprilTagWidth / 2.0;
    double[][] offsets = {
      {halfSize, -halfSize}, {-halfSize, -halfSize}, {-halfSize, halfSize}, {halfSize, halfSize}
    };
    Translation3d[] corners = new Translation3d[offsets.length];
    for (int i = 0; i < offsets.length; i++) {
      corners[i] =
          tagPose
              .getTranslation()
              .plus(
                  new Translation3d(0.0, offsets[i][0], offsets[i][1])
                      .rotateBy(tagPose.getRotation()));
    }
    return corners;
  }

  /**
   * Returns the angle between the direction the tag faces (its x axis) and the direction from the
   * tag to the camera: zero if the camera views the tag straight on.
   */
  private static double getViewingAngleRadians(Pose3d cameraPose, Pose3d tagPose) {
    Translation3d normal = new Translation3d(1.0, 0.0, 0.0).rotateBy(tagPose.getRotation());
    Translation3d tagToCamera = cameraPose.getTranslation().minus(tagPose.getTranslation());
    return Math.acos(Math.clamp(normal.dot(tagToCamera) / tagToCamera.getNorm(), -1.0, 1.0));
  }

  /**
   * Returns the other camera pose that fits a single tag's corners. From this pose, the tag appears
   * in the same place in the image but turned the same angle the other way: the direction the tag
   * faces is mirrored across the line from the camera to the tag. For example, if the camera views
   * the tag from 30 degrees to the tag's left, the mirrored camera pose views it from 30 degrees to
   * the tag's right, at the same distance.
   *
   * @param cameraPose the camera's pose
   * @param tagPose the tag's pose
   * @return the mirrored camera pose
   */
  static Pose3d getMirroredCameraPose(Pose3d cameraPose, Pose3d tagPose) {
    Translation3d normal = new Translation3d(1.0, 0.0, 0.0).rotateBy(tagPose.getRotation());
    Translation3d tagToCamera = cameraPose.getTranslation().minus(tagPose.getTranslation());
    Translation3d lineOfSight = tagToCamera.div(tagToCamera.getNorm());
    Translation3d mirroredNormal = lineOfSight.times(2.0 * normal.dot(lineOfSight)).minus(normal);

    // turn the tag about its center so that it faces the mirrored direction, and then find where
    // the camera would have to be to see the actual tag the way it sees the turned tag
    Rotation3d mirror = new Rotation3d(normal.toVector(), mirroredNormal.toVector());
    Pose3d mirroredTagPose =
        new Pose3d(tagPose.getTranslation(), tagPose.getRotation().rotateBy(mirror));
    return tagPose.plus(new Transform3d(mirroredTagPose, cameraPose));
  }

  /**
   * Returns how much worse, in pixels, the mirrored camera pose fits a single tag's corners than
   * the correct one does. The difference between the two is due to perspective: it grows the more
   * the tag is turned away from the camera and the larger the tag appears. Running OpenCV's
   * single-tag solver (SOLVEPNP_IPPE_SQUARE) on simulated corners shows that the mirrored pose's
   * reprojection error is approximately f * s^2 * sin(angle) / (2 * sqrt(2) * d^2), where f is the
   * focal length in pixels, s is the tag's size, d is the distance to the tag, and angle is the
   * viewing angle.
   */
  private double getMirroredPoseErrorPixels(Pose3d cameraPose, Pose3d tagPose) {
    double distance = cameraPose.getTranslation().getDistance(tagPose.getTranslation());
    return this.focalLengthPixels
        * FieldConstants.aprilTagWidth
        * FieldConstants.aprilTagWidth
        * Math.sin(getViewingAngleRadians(cameraPose, tagPose))
        / (2.0 * Math.sqrt(2.0) * distance * distance);
  }

  private double sampleReprojectionError(double medianErrorPixels, double errorScale) {
    return medianErrorPixels
        * errorScale
        * Math.abs(1.0 + REPROJECTION_ERROR_VARIATION * random.nextGaussian());
  }

  private Pose3d addNoise(Pose3d pose, double translationStdDev, double rotationStdDev) {
    Translation3d translationNoise =
        new Translation3d(
            translationStdDev * random.nextGaussian(),
            translationStdDev * random.nextGaussian(),
            translationStdDev * random.nextGaussian());
    Rotation3d rotationNoise =
        new Rotation3d(
            rotationStdDev * random.nextGaussian(),
            rotationStdDev * random.nextGaussian(),
            rotationStdDev * random.nextGaussian());
    return new Pose3d(
        pose.getTranslation().plus(translationNoise), pose.getRotation().rotateBy(rotationNoise));
  }

  private static void addCameraPose(List<Double> values, double error, Pose3d pose) {
    values.add(error);
    values.add(pose.getX());
    values.add(pose.getY());
    values.add(pose.getZ());
    values.add(pose.getRotation().getQuaternion().getW());
    values.add(pose.getRotation().getQuaternion().getX());
    values.add(pose.getRotation().getQuaternion().getY());
    values.add(pose.getRotation().getQuaternion().getZ());
  }
}
