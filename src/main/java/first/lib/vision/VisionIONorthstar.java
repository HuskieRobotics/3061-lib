// Copyright (c) 2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package first.lib.vision;

import static first.lib.vision.VisionConstants.*;

import first.lib.RobotConfig;
import first.lib.util.FieldConstants;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.RobotOdometry;
import first.robot.Constants;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.timesync.TimeSyncSingleton;
import org.wpilib.driverstation.MatchState;
import org.wpilib.fields.Field;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.*;
import org.wpilib.system.Timer;
import org.wpilib.util.WPIUtilJNI;

public class VisionIONorthstar implements VisionIO {
  // the number of frames that are kept between reads; if more frames than this are published
  // between reads, the oldest are lost
  protected static final int FRAME_QUEUE_SIZE = 5;

  // from 2027, NetworkTables timestamps and WPIUtilJNI.getSystemTime are in nanoseconds
  protected static final double NANOSECONDS_PER_SECOND = 1e9;

  private final String deviceId;
  private final DoubleArraySubscriber observationSubscriber;
  private final DoubleArraySubscriber objDetectObservationSubscriber;
  private final DoubleArraySubscriber powerMetricsSubscriber;
  private final IntegerSubscriber fpsAprilTagsSubscriber;
  private final IntegerSubscriber fpsObjDetectSubscriber;
  private final BooleanSubscriber timeSyncedSubscriber;
  private final DoubleSubscriber timeSyncCorrectionSubscriber;
  private final StringPublisher eventNamePublisher;
  private final IntegerPublisher matchTypePublisher;
  private final IntegerPublisher matchNumberPublisher;
  private final IntegerPublisher timestampPublisher;
  private final BooleanPublisher isRecordingPublisher;
  private final DoublePublisher throttleFpsPublisher;

  private final List<VisionIO.PoseObservation> observations = new ArrayList<>();
  private final Field field;
  private final Transform3d robotToCameraTransform;

  private final LoggedTunableNumber exposure;
  private final LoggedTunableNumber gain;
  private final LoggedTunableNumber denoise;

  private final IntegerPublisher exposurePublisher;
  private final DoublePublisher gainPublisher;
  private final DoublePublisher denoisePublisher;

  public VisionIONorthstar(
      FieldConstants.AprilTagLayoutType layoutType, RobotConfig.CameraConfig camera) {
    this.deviceId = "northstar_" + camera.location();
    this.robotToCameraTransform = camera.robotToCameraTransform();
    this.field = layoutType.getLayout();
    String layoutString = layoutType.getLayoutString();
    var northstarTable = NetworkTableInstance.getDefault().getTable(this.deviceId);
    var powerTable = NetworkTableInstance.getDefault().getTable("northstar_power");
    var configTable = northstarTable.getSubTable("config");

    configTable.getStringTopic("camera_id").publish().set(camera.id());
    configTable.getIntegerTopic("camera_resolution_width").publish().set(camera.width());
    configTable.getIntegerTopic("camera_resolution_height").publish().set(camera.height());
    configTable.getIntegerTopic("camera_auto_exposure").publish().set(camera.autoExposure());
    exposurePublisher = configTable.getIntegerTopic("camera_exposure").publish();
    exposurePublisher.set(camera.exposure());
    gainPublisher = configTable.getDoubleTopic("camera_gain").publish();
    gainPublisher.set(camera.gain());
    denoisePublisher = configTable.getDoubleTopic("camera_denoise").publish();
    denoisePublisher.set(camera.denoise());
    configTable.getDoubleTopic("fiducial_size_m").publish().set(FieldConstants.aprilTagWidth);
    configTable.getStringTopic("tag_layout").publish().set(layoutString);
    // Northstar's simulated camera draws the tags it would see from the robot's pose, so it needs
    // to know where the camera is on the robot; on the robot, Northstar ignores this
    Quaternion robotToCameraRotation = robotToCameraTransform.getRotation().getQuaternion();
    configTable
        .getDoubleArrayTopic("robot_to_camera")
        .publish()
        .set(
            new double[] {
              robotToCameraTransform.getX(),
              robotToCameraTransform.getY(),
              robotToCameraTransform.getZ(),
              robotToCameraRotation.getW(),
              robotToCameraRotation.getX(),
              robotToCameraRotation.getY(),
              robotToCameraRotation.getZ()
            });
    isRecordingPublisher = configTable.getBooleanTopic("is_recording").publish();
    isRecordingPublisher.set(false);
    timestampPublisher = configTable.getIntegerTopic("timestamp").publish();
    eventNamePublisher = configTable.getStringTopic("event_name").publish();
    matchTypePublisher = configTable.getIntegerTopic("match_type").publish();
    matchNumberPublisher = configTable.getIntegerTopic("match_number").publish();
    throttleFpsPublisher = configTable.getDoubleTopic("throttle_fps").publish();
    throttleFpsPublisher.set(-1.0); // don't throttle by default

    var outputTable = northstarTable.getSubTable("output");
    observationSubscriber =
        outputTable
            .getDoubleArrayTopic("observations")
            .subscribe(
                new double[] {},
                PubSubOption.KEEP_DUPLICATES,
                PubSubOption.SEND_ALL,
                PubSubOption.pollStorage(FRAME_QUEUE_SIZE),
                PubSubOption.periodic(0.01));
    objDetectObservationSubscriber =
        outputTable
            .getDoubleArrayTopic("objdetect_observations")
            .subscribe(
                new double[] {},
                PubSubOption.KEEP_DUPLICATES,
                PubSubOption.SEND_ALL,
                PubSubOption.pollStorage(FRAME_QUEUE_SIZE),
                PubSubOption.periodic(0.01));
    fpsAprilTagsSubscriber = outputTable.getIntegerTopic("fps_apriltags").subscribe(0);
    fpsObjDetectSubscriber = outputTable.getIntegerTopic("fps_objdetect").subscribe(0);
    timeSyncedSubscriber = outputTable.getBooleanTopic("time_synced").subscribe(false);
    timeSyncCorrectionSubscriber =
        outputTable.getDoubleTopic("time_sync_correction").subscribe(0.0);
    powerMetricsSubscriber =
        powerTable
            .getSubTable("output")
            .getDoubleArrayTopic("power_metrics")
            .subscribe(new double[] {});

    exposure =
        new LoggedTunableNumber("Vision/" + camera.location() + "/Exposure", camera.exposure());
    gain = new LoggedTunableNumber("Vision/" + camera.location() + "/Gain", camera.gain());
    denoise = new LoggedTunableNumber("Vision/" + camera.location() + "/Denoise", camera.denoise());

    startTimeSyncServer();
  }

  /**
   * Starts the server that Northstar syncs its clock to. NetworkTables syncs a client's clock to
   * the robot's only once, when it connects, so the timestamps of Northstar's frames would drift by
   * tens of milliseconds an hour. Instead, Northstar measures the difference between its clock and
   * the robot's every second, using PhotonVision's time sync protocol, and corrects its timestamps.
   * PhotonVision's cameras use the same server, so it is only started once.
   */
  protected void startTimeSyncServer() {
    TimeSyncSingleton.load();
  }

  public void updateInputs(
      VisionIOInputs inputs,
      AprilTagVisionIOInputs aprilTagInputs,
      ObjDetectVisionIOInputs objDetectInputs) {

    observations.clear();

    // Update NT connection status
    inputs.connected = isConnected();

    // Update whether Northstar's clock is synced to the robot's
    inputs.timeSynced = isTimeSynced();
    inputs.timeSyncCorrectionSecs = timeSyncCorrectionSubscriber.get();

    // Publish timestamp, in seconds
    timestampPublisher.set((long) (WPIUtilJNI.getSystemTime() / NANOSECONDS_PER_SECOND));

    eventNamePublisher.set(MatchState.getEventName());
    matchTypePublisher.set(MatchState.getMatchType().ordinal());
    matchNumberPublisher.set(MatchState.getMatchNumber());

    // Get AprilTag data
    inputs.receivingFrames = false;
    var aprilTagQueue = readAprilTagFrames();
    for (int i = 0; i < aprilTagQueue.length; i++) {
      inputs.receivingFrames = true;
      processAprilTagFrame(
          aprilTagQueue[i].timestamp / NANOSECONDS_PER_SECOND,
          aprilTagQueue[i].value,
          observations);
    }
    inputs.poseObservations = observations.toArray(new PoseObservation[0]);
    aprilTagInputs.fps = getAprilTagFps();

    if (Constants.ENABLE_EXTRA_LOGGING) {
      aprilTagInputs.timestamps = new double[aprilTagQueue.length];
      aprilTagInputs.frames = new double[aprilTagQueue.length][];
      for (int i = 0; i < aprilTagQueue.length; i++) {
        aprilTagInputs.timestamps[i] = aprilTagQueue[i].timestamp / NANOSECONDS_PER_SECOND;
        aprilTagInputs.frames[i] = aprilTagQueue[i].value;
      }
    }

    // Get object detection data
    var objDetectQueue = objDetectObservationSubscriber.readQueue();
    objDetectInputs.timestamps = new double[objDetectQueue.length];
    objDetectInputs.frames = new double[objDetectQueue.length][];
    for (int i = 0; i < objDetectQueue.length; i++) {
      objDetectInputs.timestamps[i] = objDetectQueue[i].timestamp / NANOSECONDS_PER_SECOND;
      objDetectInputs.frames[i] = objDetectQueue[i].value;
    }
    objDetectInputs.fps = fpsObjDetectSubscriber.get();

    // Get power metrics
    double[] powerMetrics = getPowerMetrics();
    if (powerMetrics.length >= 4) {
      inputs.cpuPower = powerMetrics[0];
      inputs.gpuPower = powerMetrics[1];
      inputs.anePower = powerMetrics[2];
      switch ((int) powerMetrics[3]) {
        case 0:
          inputs.thermalPressure = "Nominal";
          break;
        case 1:
          inputs.thermalPressure = "Fair";
          break;
        case 2:
          inputs.thermalPressure = "Serious";
          break;
        case 3:
          inputs.thermalPressure = "Critical";
          break;
        default:
          inputs.thermalPressure = "Unknown";
      }
    }

    LoggedTunableNumber.ifChanged(
        hashCode(),
        cameraSettings -> {
          exposurePublisher.set((int) exposure.get());
          gainPublisher.set(gain.get());
          denoisePublisher.set(denoise.get());
        },
        exposure,
        gain,
        denoise);
  }

  /**
   * Returns true if this camera's Northstar instance is connected to NetworkTables.
   *
   * @return true if this camera's Northstar instance is connected
   */
  protected boolean isConnected() {
    for (var client : NetworkTableInstance.getDefault().getConnections()) {
      if (client.remoteId.startsWith(this.deviceId)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Returns true if Northstar reports that its clock is synced to the robot's. If it isn't, the
   * timestamps of its frames may be off by tens of milliseconds.
   *
   * @return true if Northstar's clock is synced to the robot's
   */
  protected boolean isTimeSynced() {
    return timeSyncedSubscriber.get();
  }

  /**
   * Returns the AprilTag frames that Northstar has published since the last call. Each frame's
   * timestamp is the time at which the image was captured, in nanoseconds; refer to
   * processAprilTagFrame for the layout of its values.
   *
   * @return the AprilTag frames published since the last call
   */
  protected TimestampedDoubleArray[] readAprilTagFrames() {
    return observationSubscriber.readQueue();
  }

  /**
   * Returns the rate, in frames per second, at which Northstar is processing AprilTag frames.
   *
   * @return the AprilTag frame rate
   */
  protected long getAprilTagFps() {
    return fpsAprilTagsSubscriber.get();
  }

  /**
   * Returns the power metrics published by the Northstar coprocessor: CPU power, GPU power, ANE
   * power, and thermal pressure (0 = nominal, 1 = fair, 2 = serious, 3 = critical).
   *
   * @return the power metrics, or an empty array if none have been published
   */
  protected double[] getPowerMetrics() {
    return powerMetricsSubscriber.get();
  }

  public void setRecording(boolean active) {
    isRecordingPublisher.set(active);
  }

  public void setThrottleFps(double fps) {
    throttleFpsPublisher.set(fps);
  }

  /**
   * Converts one AprilTag frame published by Northstar into a pose observation. A frame's values
   * are laid out as follows:
   *
   * <ul>
   *   <li>the number of camera poses: 0 if no pose was solved, 1 if multiple tags were seen, or 2
   *       if a single tag was seen
   *   <li>for each camera pose: its reprojection error, in pixels, followed by the camera's
   *       field-relative pose as x, y, z, qw, qx, qy, qz
   *   <li>the number of tags seen, followed by the ID of each tag
   *   <li>for each tag seen: its ID, the angles to its four corners, and its distance (not used)
   * </ul>
   *
   * <p>When a single tag is seen, the two camera poses are the two solutions that fit the tag's
   * corners, and the one with the lower reprojection error is first. The chosen pose's reprojection
   * error is stored in the observation's averageAmbiguity field. When multiple tags are seen, the
   * reprojection error is stored in its reprojectionError field.
   *
   * @param timestamp the time at which the frame's image was captured, in seconds
   * @param values the frame's values
   * @param observations the list to which the pose observation, if any, is added
   */
  private void processAprilTagFrame(
      double timestamp, double[] values, List<PoseObservation> observations) {

    // Exit if blank frame
    if (values.length == 0 || values[0] == 0) {
      return;
    }

    // Switch based on number of poses
    Pose3d cameraPose = null;
    PoseObservationType observationType = PoseObservationType.SINGLE_TAG;
    double ambiguity = 0.0;
    double reprojectionError = 0.0;
    long tagsSeenBitMap = 0;

    switch ((int) values[0]) {
      case 1:
        reprojectionError = values[1];
        // One pose (multi-tag), use directly
        cameraPose =
            new Pose3d(
                values[2],
                values[3],
                values[4],
                new Rotation3d(new Quaternion(values[5], values[6], values[7], values[8])));
        observationType = PoseObservationType.MULTI_TAG;
        break;
      case 2:
        // Two poses (one tag), disambiguate
        double error0 = values[1];
        double error1 = values[9];
        Pose3d cameraPose0 =
            new Pose3d(
                values[2],
                values[3],
                values[4],
                new Rotation3d(new Quaternion(values[5], values[6], values[7], values[8])));
        Pose3d cameraPose1 =
            new Pose3d(
                values[10],
                values[11],
                values[12],
                new Rotation3d(new Quaternion(values[13], values[14], values[15], values[16])));

        Transform3d cameraToRobot = this.robotToCameraTransform.inverse();
        Pose3d robotPose0 = cameraPose0.plus(cameraToRobot);
        Pose3d robotPose1 = cameraPose1.plus(cameraToRobot);

        // Check for ambiguity and select based on estimated rotation
        if (error0 < error1 * AMBIGUITY_THRESHOLD || error1 < error0 * AMBIGUITY_THRESHOLD) {
          Rotation2d currentRotation = RobotOdometry.getInstance().getEstimatedPose().getRotation();
          Rotation2d visionRotation0 = robotPose0.toPose2d().getRotation();
          Rotation2d visionRotation1 = robotPose1.toPose2d().getRotation();
          if (RobotBase.isEnabled()) {
            if (Math.abs(currentRotation.minus(visionRotation0).getRadians())
                < Math.abs(currentRotation.minus(visionRotation1).getRadians())) {
              cameraPose = cameraPose0;
              ambiguity = error0;
            } else {
              cameraPose = cameraPose1;
              ambiguity = error1;
            }
          } else {
            if (error0 < error1) {
              cameraPose = cameraPose0;
              ambiguity = error0;
            } else {
              cameraPose = cameraPose1;
              ambiguity = error1;
            }
          }
        }
        break;
    }

    // Exit if no data
    if (cameraPose == null) {
      return;
    }

    List<Pose3d> tagPoses = new ArrayList<>();
    int startIndex = (values[0] == 1 ? 9 : 17);
    if (startIndex < values.length) {
      int tagCount = (int) values[startIndex];
      for (int i = startIndex + 1; i < startIndex + 1 + tagCount && i < values.length; i++) {
        int tagId = (int) values[i];
        tagsSeenBitMap |= 1L << tagId;
        Optional<Pose3d> tagPose = field.getTagPose(tagId);
        tagPose.ifPresent(tagPoses::add);
      }
    }
    if (tagPoses.isEmpty()) return;

    // Calculate average distance to tag
    double totalDistance = 0.0;
    for (Pose3d tagPose : tagPoses) {
      totalDistance += tagPose.getTranslation().getDistance(cameraPose.getTranslation());
    }
    double avgDistance = totalDistance / tagPoses.size();

    observations.add(
        new PoseObservation(
            timestamp,
            cameraPose,
            Timer.getTimestamp() - timestamp,
            ambiguity,
            reprojectionError,
            tagsSeenBitMap,
            tagPoses.size(),
            avgDistance,
            observationType));
  }
}
