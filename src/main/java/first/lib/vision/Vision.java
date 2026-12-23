package first.lib.vision;

import static first.lib.vision.VisionConstants.*;
import static first.robot.Constants.*;

import first.lib.RobotConfig;
import first.lib.RobotConfig.CameraConfig;
import first.lib.util.FieldConstants;
import first.lib.util.LoggedTracer;
import first.lib.util.LoggedTunableBoolean;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.RobotOdometry;
import first.lib.vision.VisionIO.PoseObservation;
import first.lib.vision.VisionIO.PoseObservationType;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * The Vision subsystem is responsible for updating the robot's estimated pose based on a collection
 * of cameras capturing AprilTags. The Vision subsystem is comprised of multiple VisionIO objects,
 * each of which is responsible for producing a single PhotonPipelineResult. There is a one-to-one
 * relationship between each VisionIO object and each co-processor (e.g., Raspberry Pi) running
 * PhotonVision.
 */
public class Vision extends SubsystemBase {
  private VisionIO[] visionIOs;
  private final VisionIOInputsAutoLogged[] inputs;
  private final AprilTagVisionIOInputsAutoLogged[] aprilTagInputs;
  private final ObjDetectVisionIOInputsAutoLogged[] objDetectInputs;

  private final Debouncer fmsAttachedDebouncer = new Debouncer(3.0, DebounceType.RISING);
  private final LoggedNetworkBoolean recordingRequest =
      new LoggedNetworkBoolean("/Vision/Enable Recording", false);

  private double[] lastTimestamps;
  private int[] cyclesWithNoResults;
  private int[] updatePoseCount;
  private int[] rejectedPoseCount;

  private static final double DISCONNECTED_TIMEOUT_SECONDS = 0.5;
  private final Timer[] disconnectedTimers;
  private Alert[] disconnectedAlerts;
  private Alert[] notTimeSyncedAlerts;

  // RobotConfig.getCameraConfigs creates new CameraConfig objects each time that it is invoked; so,
  // the cameras' configs are read once rather than every iteration
  private final CameraConfig[] cameraConfigs;

  // the strings that periodic uses for each camera every iteration; refer to CameraStrings
  private final CameraStrings[] cameraStrings;

  private List<Integer> camerasToConsider = new ArrayList<>();
  // camerasToConsider as logged, which is only rebuilt when the cameras to consider change
  private String camerasToConsiderText;

  private Field layout;

  private Alert northstarThermalAlertWarning =
      new Alert(
          "northstarThermalWarning",
          "Northstar co-processor thermal pressure is high.",
          Alert.Level.MEDIUM);
  private Alert northstarThermalAlertError =
      new Alert(
          "northstarThermalError",
          "Northstar co-processor thermal pressure is critical!",
          Alert.Level.HIGH);

  private boolean isEnabled = true;
  private final Debouncer isVisionUpdatingDebounce =
      new Debouncer(0.1, Debouncer.DebounceType.FALLING);

  private Pose3d mostRecentBestPose = new Pose3d();
  private double mostRecentBestPoseTimestamp = 0.0;
  private double mostRecentBestPoseStdDev = 0.0;

  private final Map<Integer, Double> lastTagDetectionTimes = new HashMap<>();
  private final Map<Pose3d, Double> lastPoseEstimationAcceptedTimes = new HashMap<>();
  private final Map<Pose3d, Double> lastPoseEstimationRejectedTimes = new HashMap<>();

  private List<Pose3d> allRobotPoses = new ArrayList<>();
  private List<Pose3d> allRobotPosesAccepted = new ArrayList<>();
  private List<Pose3d> allRobotPosesRejected = new ArrayList<>();
  private List<Pose3d> allRejectedTagPoses = new ArrayList<>();
  private List<Pose3d> allTagPoses = new ArrayList<>();
  private List<Pose3d> allDetectedObjectPoses = new ArrayList<>();

  private List<List<Pose3d>> tagPoses;
  private List<List<Pose3d>> rejectedTagPoses;
  private List<List<Pose3d>> cameraPoses;
  private List<List<Pose3d>> robotPoses;
  private List<List<Pose3d>> robotPosesAccepted;
  private List<List<Pose3d>> robotPosesRejected;

  private final CameraTransformCalibrator cameraTransformCalibrator;

  // a dashboard button (e.g., an Elastic Toggle Button) that starts calibrating the robot-to-camera
  // transforms; readAndWrite is true so that it works when tuning mode is disabled
  private final LoggedTunableBoolean calibrateCameraTransformsButton =
      new LoggedTunableBoolean("Vision/Calibrate Camera Transforms", false, true);

  private final LoggedTunableNumber latencyAdjustmentSeconds =
      new LoggedTunableNumber("Vision/LatencyAdjustmentSeconds", 0.0);
  private final LoggedTunableNumber ambiguityScaleFactor =
      new LoggedTunableNumber("Vision/AmbiguityScaleFactor", AMBIGUITY_SCALE_FACTOR);
  private final LoggedTunableNumber reprojectionErrorScaleFactor =
      new LoggedTunableNumber(
          "Vision/ReprojectionErrorScaleFactor", REPROJECTION_ERROR_SCALE_FACTOR);
  private final LoggedTunableNumber xyStdDevCoefficient =
      new LoggedTunableNumber("Vision/XYStdDevCoefficient", X_Y_STD_DEV_COEFFICIENT);
  private final LoggedTunableNumber thetaStdDevCoefficient =
      new LoggedTunableNumber("Vision/ThetaStdDevCoefficient", THETA_STD_DEV_COEFFICIENT);

  /**
   * Create a new Vision subsystem. The number of VisionIO objects passed to the constructor must
   * match the number of robot-to-camera transforms returned by the RobotConfig singleton.
   *
   * @param visionIO One or more VisionIO objects, each of which is responsible for producing a
   *     single single PhotonPipelineResult. There is a one-to-one relationship between each
   *     VisionIO object and each co-processor (e.g., Raspberry Pi) running PhotonVision.
   */
  public Vision(VisionIO[] visionIOs) {
    this.visionIOs = visionIOs;
    this.lastTimestamps = new double[visionIOs.length];
    this.cyclesWithNoResults = new int[visionIOs.length];
    this.updatePoseCount = new int[visionIOs.length];
    this.rejectedPoseCount = new int[visionIOs.length];
    this.inputs = new VisionIOInputsAutoLogged[visionIOs.length];
    this.aprilTagInputs = new AprilTagVisionIOInputsAutoLogged[visionIOs.length];
    this.objDetectInputs = new ObjDetectVisionIOInputsAutoLogged[visionIOs.length];
    this.disconnectedTimers = new Timer[visionIOs.length];
    this.disconnectedAlerts = new Alert[visionIOs.length];
    this.notTimeSyncedAlerts = new Alert[visionIOs.length];
    this.camerasToConsider = new ArrayList<>();
    this.cameraConfigs = RobotConfig.getInstance().getCameraConfigs();
    this.cameraStrings = new CameraStrings[visionIOs.length];

    tagPoses = new ArrayList<>(visionIOs.length);
    rejectedTagPoses = new ArrayList<>(visionIOs.length);
    cameraPoses = new ArrayList<>(visionIOs.length);
    robotPoses = new ArrayList<>(visionIOs.length);
    robotPosesAccepted = new ArrayList<>(visionIOs.length);
    robotPosesRejected = new ArrayList<>(visionIOs.length);

    for (int i = 0; i < visionIOs.length; i++) {
      this.inputs[i] = new VisionIOInputsAutoLogged();
      this.aprilTagInputs[i] = new AprilTagVisionIOInputsAutoLogged();
      this.objDetectInputs[i] = new ObjDetectVisionIOInputsAutoLogged();
      String location = this.cameraConfigs[i].location();
      this.cameraStrings[i] = CameraStrings.forCamera(location);
      this.disconnectedAlerts[i] =
          new Alert(
              "camera" + location + "Disconnect",
              "camera " + location + " is disconnected",
              Alert.Level.HIGH);
      this.notTimeSyncedAlerts[i] =
          new Alert(
              "camera" + location + "TimeSync",
              "camera "
                  + location
                  + "'s clock isn't synced to the robot's; its timestamps may be off",
              Alert.Level.MEDIUM);
      this.camerasToConsider.add(i);
      this.camerasToConsiderText = this.camerasToConsider.toString();

      tagPoses.add(new ArrayList<>());
      rejectedTagPoses.add(new ArrayList<>());
      cameraPoses.add(new ArrayList<>());
      robotPoses.add(new ArrayList<>());
      robotPosesAccepted.add(new ArrayList<>());
      robotPosesRejected.add(new ArrayList<>());
    }

    for (int i = 0; i < visionIOs.length; i++) {
      disconnectedTimers[i] = new Timer();
      disconnectedTimers[i].start();
    }

    this.layout = FieldConstants.defaultAprilTagType.getLayout();
    Pose3d[] aprilTagsPoses = new Pose3d[this.layout.getTags().size()];
    for (int i = 0; i < aprilTagsPoses.length; i++) {
      aprilTagsPoses[i] = this.layout.getTags().get(i).getPose();
    }
    Logger.recordOutput(SUBSYSTEM_NAME + "/AprilTagsPoses", aprilTagsPoses);

    this.cameraTransformCalibrator = new CameraTransformCalibrator(visionIOs.length);
    new Trigger(calibrateCameraTransformsButton::get).onTrue(getCalibrateCameraTransformsCommand());
  }

  /**
   * Returns a command that calibrates each camera's robot-to-camera transform. The robot must be
   * stationary at each camera's {@link
   * first.lib.RobotConfig.CameraConfig#poseForRobotToCameraTransformCalibration()} with the camera
   * able to see the AprilTags. The command collects observations for {@link
   * VisionConstants#CAMERA_CALIBRATION_DURATION_SECS} seconds and then logs and prints the average
   * transform for each camera (see {@link CameraTransformCalibrator}). It runs while the robot is
   * disabled.
   *
   * <p>This command is started by the "Vision/Calibrate Camera Transforms" dashboard button (under
   * /Tuning in NetworkTables), which it resets when it ends.
   *
   * @return the command
   */
  public Command getCalibrateCameraTransformsCommand() {
    return Commands.sequence(
            Commands.runOnce(cameraTransformCalibrator::start),
            Commands.waitSeconds(CAMERA_CALIBRATION_DURATION_SECS),
            Commands.runOnce(cameraTransformCalibrator::finish))
        .finallyDo(
            () -> {
              cameraTransformCalibrator.stop();
              calibrateCameraTransformsButton.set(false);
            })
        .ignoringDisable(true)
        .withName("CalibrateCameraTransforms");
  }

  /**
   * This method is invoked each iteration of the scheduler. It updates the inputs for each of the
   * VisionIO objects and, for each, updates the pose estimator based on the most recent detected
   * AprilTags.
   */
  @Override
  public void periodic() {
    boolean isVisionUpdating = false;
    boolean northstarThermalHigh = false;
    boolean northstarThermalCritical = false;
    northstarThermalAlertWarning.set(false);
    northstarThermalAlertError.set(false);

    for (int cameraIndex = 0; cameraIndex < visionIOs.length; cameraIndex++) {
      visionIOs[cameraIndex].updateInputs(
          inputs[cameraIndex], aprilTagInputs[cameraIndex], objDetectInputs[cameraIndex]);
      Logger.processInputs(cameraStrings[cameraIndex].logKey(), inputs[cameraIndex]);
      Logger.processInputs(
          cameraStrings[cameraIndex].aprilTagsLogKey(), aprilTagInputs[cameraIndex]);
      Logger.processInputs(
          cameraStrings[cameraIndex].objDetectLogKey(), objDetectInputs[cameraIndex]);

      // Northstar reports its thermal pressure as Nominal, Fair, Serious, or Critical; refer to
      // VisionIONorthstar.updateInputs
      if (inputs[cameraIndex].thermalPressure.equals("Critical")) {
        northstarThermalCritical = true;
      } else if (inputs[cameraIndex].thermalPressure.equals("Serious")) {
        northstarThermalHigh = true;
      }
    }

    if (northstarThermalCritical) {
      northstarThermalAlertError.set(true);
    } else if (northstarThermalHigh) {
      northstarThermalAlertWarning.set(true);
    }

    // Update recording state
    boolean shouldRecord =
        // Ensure that match info can be published before recording
        fmsAttachedDebouncer.calculate(RobotState.isFMSAttached()) || recordingRequest.get();
    for (VisionIO io : this.visionIOs) {
      io.setRecording(shouldRecord);
    }

    // Update disconnected alerts & LEDs
    boolean anyNTDisconnected = false;
    for (int i = 0; i < visionIOs.length; i++) {
      if (inputs[i].receivingFrames
          || objDetectInputs[i].timestamps.length > 0
          || inputs[i].poseObservations.length > 0) {
        disconnectedTimers[i].reset();
      }
      boolean disconnected =
          disconnectedTimers[i].hasElapsed(DISCONNECTED_TIMEOUT_SECONDS) || !inputs[i].connected;
      if (disconnected) {
        disconnectedAlerts[i].setText(
            inputs[i].connected
                ? cameraStrings[i].notPublishingAlertText()
                : cameraStrings[i].disconnectedAlertText());
      }
      disconnectedAlerts[i].set(disconnected);
      notTimeSyncedAlerts[i].set(inputs[i].connected && !inputs[i].timeSynced);
      Logger.recordOutput(cameraStrings[i].sendingFramesLogKey(), !disconnected);
      anyNTDisconnected = anyNTDisconnected || !inputs[i].connected;
    }

    this.allRobotPoses.clear();
    this.allRobotPosesAccepted.clear();
    this.allRobotPosesRejected.clear();
    this.allTagPoses.clear();
    this.allRejectedTagPoses.clear();
    this.allDetectedObjectPoses.clear();

    Matrix<N3, N1> stdDev = null;

    for (int cameraIndex = 0; cameraIndex < visionIOs.length; cameraIndex++) {
      String cameraLogKey = cameraStrings[cameraIndex].logKey();
      this.cyclesWithNoResults[cameraIndex] += 1;

      // Initialize logging values
      tagPoses.get(cameraIndex).clear();
      rejectedTagPoses.get(cameraIndex).clear();
      cameraPoses.get(cameraIndex).clear();
      robotPoses.get(cameraIndex).clear();
      robotPosesAccepted.get(cameraIndex).clear();
      robotPosesRejected.get(cameraIndex).clear();

      for (PoseObservation observation : inputs[cameraIndex].poseObservations) {
        // only process the vision data if the timestamp is newer than the last one and if the
        // timestamp is in the past (rarely an observation can report a timestamp in the future if
        // the code has restarted and receives older data)
        if (observation.timestamp() < Timer.getTimestamp()
            && this.lastTimestamps[cameraIndex] < observation.timestamp()) {

          if (cameraTransformCalibrator.isCollecting()) {
            logCameraTransforms(cameraIndex, observation);
            cameraTransformCalibrator.addObservation(cameraIndex, observation);
          }

          // Initialize logging values
          this.lastTimestamps[cameraIndex] = observation.timestamp();
          cameraPoses.get(cameraIndex).add(observation.cameraPose());
          Pose3d estimatedRobotPose3d =
              observation
                  .cameraPose()
                  .plus(this.cameraConfigs[cameraIndex].robotToCameraTransform().inverse());
          Pose2d estimatedRobotPose2d = estimatedRobotPose3d.toPose2d();
          robotPoses.get(cameraIndex).add(estimatedRobotPose3d);

          // only update the pose estimator if the vision subsystem is enabled and the vision's
          // estimated pose is on (or very close to) the field
          // for multi-tag strategies, ensure the reprojection error is less than the threshold; for
          // single-tag, ensure the ambiguity is less than the threshold.
          // when deciding whether to accept a pose for pose reset, don't check if the gyro and
          // vision pose estimate rotates are aligned
          boolean acceptPoseForPoseReset =
              isEnabled
                  && this.camerasToConsider.contains(cameraIndex)
                  && (observation.type() == PoseObservationType.MULTI_TAG
                      || observation.averageAmbiguity() < AMBIGUITY_THRESHOLD)
                  && (observation.type() == PoseObservationType.SINGLE_TAG
                      || Math.abs(observation.reprojectionError()) < REPROJECTION_ERROR_THRESHOLD)
                  && poseIsOnField(estimatedRobotPose3d);
          boolean acceptPose =
              acceptPoseForPoseReset
                  && (arePoseRotationsReasonable(estimatedRobotPose3d)
                      || observation.type() == PoseObservationType.MULTI_TAG
                      || RobotBase.isDisabled());

          if (acceptPoseForPoseReset) {
            stdDev = getStandardDeviations(cameraIndex, observation);
            // if the most-recent "best pose" is too old, capture a new one regardless of its
            // standard deviation values; otherwise, only capture a new one if its standard
            // deviation is lower than the current best pose
            if (mostRecentBestPoseTimestamp < Timer.getTimestamp() - BEST_POSE_TIME_THRESHOLD_SECS
                || mostRecentBestPoseStdDev > stdDev.get(0, 0)) {
              mostRecentBestPose = estimatedRobotPose3d;
              mostRecentBestPoseTimestamp = observation.timestamp();
              mostRecentBestPoseStdDev = stdDev.get(0, 0);
            }
          }

          if (acceptPose) {
            // get tag poses and update last detection times; the tags' IDs are numbered from 1 to
            // the number of tags
            final int finalCameraIndex = cameraIndex;
            for (int tagID = 1; tagID <= FieldConstants.aprilTagCount; tagID++) {
              if ((observation.tagsSeenBitMap() & (1L << tagID)) != 0) {
                if (ENABLE_POSE_PERSISTENCE_LOGGING) {
                  lastTagDetectionTimes.put(tagID, Timer.getTimestamp());
                }
                Optional<Pose3d> tagPose = this.layout.getTagPose(tagID);
                tagPose.ifPresent(e -> tagPoses.get(finalCameraIndex).add(e));
              }
            }
            robotPosesAccepted.get(cameraIndex).add(estimatedRobotPose3d);
            if (ENABLE_POSE_PERSISTENCE_LOGGING) {
              lastPoseEstimationAcceptedTimes.put(estimatedRobotPose3d, Timer.getTimestamp());
            }

            RobotOdometry.getInstance()
                .addVisionMeasurement(
                    estimatedRobotPose2d,
                    observation.timestamp(),
                    latencyAdjustmentSeconds.get(),
                    stdDev);

            this.updatePoseCount[cameraIndex]++;

            // if there are multiple observations, only the last will be logged, which is fine
            Logger.recordOutput(
                cameraStrings[cameraIndex].updatePoseCountLogKey(),
                this.updatePoseCount[cameraIndex]);
          } else {

            if (isEnabled && this.camerasToConsider.contains(cameraIndex)) {
              this.rejectedPoseCount[cameraIndex]++;
              Logger.recordOutput(
                  cameraStrings[cameraIndex].rejectedPoseCountLogKey(),
                  this.rejectedPoseCount[cameraIndex]);
            }

            robotPosesRejected.get(cameraIndex).add(estimatedRobotPose3d);
            final int finalCameraIndex = cameraIndex;
            for (int tagID = 1; tagID <= FieldConstants.aprilTagCount; tagID++) {
              if ((observation.tagsSeenBitMap() & (1L << tagID)) != 0) {
                Optional<Pose3d> tagPose = this.layout.getTagPose(tagID);
                tagPose.ifPresent(e -> rejectedTagPoses.get(finalCameraIndex).add(e));
              }
            }
            if (ENABLE_POSE_PERSISTENCE_LOGGING) {
              lastPoseEstimationRejectedTimes.put(estimatedRobotPose3d, Timer.getTimestamp());
            }
          }
          this.cyclesWithNoResults[cameraIndex] = 0;
          isVisionUpdating = true;
        }
      }

      // Record detected object observations
      for (int frameIndex = 0;
          frameIndex < objDetectInputs[cameraIndex].timestamps.length;
          frameIndex++) {
        double[] frame = objDetectInputs[cameraIndex].frames[frameIndex];
        for (int i = 0; i < frame.length; i += 10) {
          if (frame[i + 1] > OBJECT_DETECT_CONFIDENCE_THRESHOLD) {
            double[] tx = new double[4];
            double[] ty = new double[4];
            for (int z = 0; z < 4; z++) {
              tx[z] = frame[i + 2 + (2 * z)];
              ty[z] = frame[i + 2 + (2 * z) + 1];
            }
            Pose3d currentRobotPose = new Pose3d(RobotOdometry.getInstance().getEstimatedPose());
            Pose3d cameraPose =
                currentRobotPose.plus(this.cameraConfigs[cameraIndex].robotToCameraTransform());
            Translation2d detectedObjectOffsetFromCamera = new Translation2d(1.0, tx[0]);
            // convert the offset in the frame of the camera pose back into the field frame
            Translation2d fieldRelativeDetectedObjectOffset =
                detectedObjectOffsetFromCamera.rotateBy(cameraPose.toPose2d().getRotation());
            allDetectedObjectPoses.add(
                cameraPose.plus(
                    new Transform3d(
                        fieldRelativeDetectedObjectOffset.getX(),
                        fieldRelativeDetectedObjectOffset.getY(),
                        0.0,
                        cameraPose.getRotation())));
          }
        }
      }

      Logger.recordOutput(
          cameraStrings[cameraIndex].cyclesWithNoResultsLogKey(),
          this.cyclesWithNoResults[cameraIndex]);

      if (ENABLE_EXTRA_LOGGING) {
        // Log data for this camera
        if (stdDev != null) {
          Logger.recordOutput(cameraLogKey + "/StdDevX", stdDev.get(0, 0));
          Logger.recordOutput(cameraLogKey + "/StdDevY", stdDev.get(1, 0));
          Logger.recordOutput(cameraLogKey + "/StdDevT", stdDev.get(2, 0));
        }
        Logger.recordOutput(
            cameraLogKey + "/LatencySecs", Timer.getTimestamp() - this.lastTimestamps[cameraIndex]);
        Logger.recordOutput(
            cameraLogKey + "/TagPoses", tagPoses.get(cameraIndex).toArray(Pose3d[]::new));
        Logger.recordOutput(
            cameraLogKey + "/RejectedTagPoses",
            rejectedTagPoses.get(cameraIndex).toArray(Pose3d[]::new));
        Logger.recordOutput(
            cameraLogKey + "/CameraPoses",
            cameraPoses.get(cameraIndex).toArray(new Pose3d[cameraPoses.get(cameraIndex).size()]));
        Logger.recordOutput(
            cameraLogKey + "/RobotPoses",
            robotPoses.get(cameraIndex).toArray(new Pose3d[robotPoses.get(cameraIndex).size()]));
        Logger.recordOutput(
            cameraLogKey + "/RobotPosesAccepted",
            robotPosesAccepted
                .get(cameraIndex)
                .toArray(new Pose3d[robotPosesAccepted.get(cameraIndex).size()]));
        Logger.recordOutput(
            cameraLogKey + "/RobotPosesRejected",
            robotPosesRejected
                .get(cameraIndex)
                .toArray(new Pose3d[robotPosesRejected.get(cameraIndex).size()]));
        Logger.recordOutput(
            cameraLogKey + "/CameraAxes",
            new Pose3d(RobotOdometry.getInstance().getEstimatedPose())
                .plus(this.cameraConfigs[cameraIndex].robotToCameraTransform()));
      }

      if (!ENABLE_POSE_PERSISTENCE_LOGGING) {
        allRobotPosesAccepted.addAll(robotPosesAccepted.get(cameraIndex));
        allRobotPosesRejected.addAll(robotPosesRejected.get(cameraIndex));
        allTagPoses.addAll(tagPoses.get(cameraIndex));
        allRejectedTagPoses.addAll(rejectedTagPoses.get(cameraIndex));
      }
    }

    // Log summary data
    if (ENABLE_POSE_PERSISTENCE_LOGGING) {
      for (Map.Entry<Pose3d, Double> entry : lastPoseEstimationAcceptedTimes.entrySet()) {
        if (Timer.getTimestamp() - entry.getValue() < POSE_LOG_TIME_SECS) {
          allRobotPosesAccepted.add(entry.getKey());
        }
      }
    }
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/RobotPosesAccepted",
        allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));

    if (ENABLE_POSE_PERSISTENCE_LOGGING) {
      for (Map.Entry<Pose3d, Double> entry : lastPoseEstimationRejectedTimes.entrySet()) {
        if (Timer.getTimestamp() - entry.getValue() < POSE_LOG_TIME_SECS) {
          allRobotPosesRejected.add(entry.getKey());
        }
      }
    }
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/RobotPosesRejected",
        allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));

    if (ENABLE_EXTRA_LOGGING) {
      allRobotPoses.addAll(allRobotPosesAccepted);
      allRobotPoses.addAll(allRobotPosesRejected);
      Logger.recordOutput(
          SUBSYSTEM_NAME + "/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
    }

    // Log detected object poses
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/DetectedObjectPoses",
        allDetectedObjectPoses.toArray(new Pose3d[allDetectedObjectPoses.size()]));

    // Log tag poses
    if (ENABLE_POSE_PERSISTENCE_LOGGING) {
      for (Map.Entry<Integer, Double> detectionEntry : lastTagDetectionTimes.entrySet()) {
        if (Timer.getTimestamp() - detectionEntry.getValue() < TAG_LOG_TIME_SECS) {
          layout.getTagPose(detectionEntry.getKey()).ifPresent(allTagPoses::add);
        }
      }
    }
    Logger.recordOutput(SUBSYSTEM_NAME + "/AprilTags", allTagPoses.toArray(Pose3d[]::new));
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/RejectedAprilTags", allRejectedTagPoses.toArray(Pose3d[]::new));

    Logger.recordOutput(SUBSYSTEM_NAME + "/IsEnabled", isEnabled);
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/IsUpdating", isVisionUpdatingDebounce.calculate(isVisionUpdating));

    Logger.recordOutput(SUBSYSTEM_NAME + "/CamerasToConsider", camerasToConsiderText);

    // Record cycle time
    LoggedTracer.record("Vision");
  }

  public void specifyCamerasToConsider(List<Integer> cameraIndices) {
    this.camerasToConsider = cameraIndices;
    this.camerasToConsiderText = cameraIndices.toString();
  }

  /**
   * Returns true if the vision subsystem is enabled.
   *
   * @return true if the vision subsystem is enabled
   */
  public boolean isEnabled() {
    return isEnabled;
  }

  /**
   * Returns the estimated robot pose based on the most recent vision data. This method is used to
   * reset the robot's odometry based solely on the vision data. As a result, it doesn't check for
   * alignment between the robot's gyro and the vision pose estimate.
   *
   * @return the estimated robot pose based on the most recent vision data
   */
  public Pose3d getBestRobotPose() {
    if (mostRecentBestPoseTimestamp > Timer.getTimestamp() - BEST_POSE_TIME_THRESHOLD_SECS) {
      return mostRecentBestPose;
    } else {
      return null;
    }
  }

  /**
   * Enable or disable the vision subsystem.
   *
   * @param enable enables the vision subsystem if true; disables if false
   */
  public void enable(boolean enable) {
    isEnabled = enable;
  }

  /**
   * Returns true if the specified pose is on the field (or within FIELD_BORDER_MARGIN_METERS in the
   * x and y directions and MAX_Z_ERROR_METERS in the z direction).
   *
   * @param pose the pose to check
   * @return true if the specified pose is on the field (or very close to it)
   */
  private boolean poseIsOnField(Pose3d pose) {
    return pose.getX() > -FIELD_BORDER_MARGIN_METERS
        && pose.getX() < layout.getFieldLength() + FIELD_BORDER_MARGIN_METERS
        && pose.getY() > -FIELD_BORDER_MARGIN_METERS
        && pose.getY() < layout.getFieldWidth() + FIELD_BORDER_MARGIN_METERS
        && Math.abs(pose.getZ()) < MAX_Z_ERROR_METERS;
  }

  private boolean arePoseRotationsReasonable(Pose3d pose) {
    return Math.abs(
            RobotOdometry.getInstance()
                .getEstimatedPose()
                .getRotation()
                .minus(pose.getRotation().toRotation2d())
                .getDegrees())
        < ROTATION_THRESHOLD_DEGREES;
  }

  /**
   * The standard deviations of the estimated pose from {@link #getEstimatedGlobalPose()}, for use
   * with {@link org.wpilib.math.estimator.SwerveDrivePoseEstimator SwerveDrivePoseEstimator}. This
   * should only be used when there are targets visible.
   *
   * @param estimatedPose The estimated pose to guess standard deviations for.
   */
  private Matrix<N3, N1> getStandardDeviations(int index, PoseObservation observation) {
    // the reprojection error is floored so that an observation that fits its tags perfectly isn't
    // treated as exact; this matters for single-tag observations too, whose heading is trusted
    // while disabled, because Northstar reports their reprojection error as zero (refer to
    // VisionIONorthstar.processAprilTagFrame)
    double reprojectionError =
        Math.max(observation.reprojectionError(), MIN_REPROJECTION_ERROR_PIXELS);

    double xyStdDev =
        xyStdDevCoefficient.get()
            * Math.pow(observation.averageTagDistance(), 2.0)
            / observation.numTags()
            * this.cameraConfigs[index].stdDevFactor();

    // for multi-tag strategies, scale the standard deviation by the reprojection error; for
    // single-tag, scale by the ambiguity
    if (observation.type() == PoseObservationType.MULTI_TAG) {
      xyStdDev *= (reprojectionErrorScaleFactor.get() * reprojectionError);
    } else {
      xyStdDev *= (ambiguityScaleFactor.get() * (observation.averageAmbiguity() + 0.1));
    }

    // only trust the rotation component for multi-tag strategies; for single-tag, set the standard
    // deviation to infinity
    double thetaStdDev =
        (observation.type() == PoseObservationType.MULTI_TAG || RobotBase.isDisabled())
            ? thetaStdDevCoefficient.get()
                * Math.pow(observation.averageTagDistance(), 2.0)
                * (reprojectionErrorScaleFactor.get() * reprojectionError)
                / observation.numTags()
                * this.cameraConfigs[index].stdDevFactor()
            : Double.POSITIVE_INFINITY;

    return VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev);
  }

  private void logCameraTransforms(int cameraIndex, PoseObservation observation) {
    // the robot-to-camera transform for this observation, assuming that the robot is at the
    // camera's calibration pose
    Pose3d cameraPose = observation.cameraPose();
    Pose3d calibrationPose =
        this.cameraConfigs[cameraIndex].poseForRobotToCameraTransformCalibration();
    Transform3d robotToCameraTransform = cameraPose.minus(calibrationPose);

    Logger.recordOutput(
        cameraStrings[cameraIndex].logKey() + "/RobotToCameraTransform", robotToCameraTransform);
    Logger.recordOutput(
        cameraStrings[cameraIndex].logKey() + "/RobotToCameraPose", calibrationPose);
  }

  /**
   * The strings that periodic uses for one camera every iteration: the keys under which the
   * camera's inputs and outputs are logged, and the text of its disconnected alert. They are built
   * once, when the subsystem is created, rather than concatenated every iteration, which would
   * create new strings for the garbage collector to clean up.
   *
   * @param logKey the key under which the camera's inputs are logged (e.g., "Vision/BR"), which
   *     prefixes the keys of the camera's other inputs and outputs
   * @param aprilTagsLogKey the key under which the camera's AprilTag inputs are logged
   * @param objDetectLogKey the key under which the camera's object detection inputs are logged
   * @param sendingFramesLogKey the key under which whether the camera is sending frames is logged
   * @param updatePoseCountLogKey the key under which the number of accepted poses is logged
   * @param rejectedPoseCountLogKey the key under which the number of rejected poses is logged
   * @param cyclesWithNoResultsLogKey the key under which the number of iterations without a pose is
   *     logged
   * @param notPublishingAlertText the text of the disconnected alert when the camera is connected
   *     to NetworkTables but isn't publishing frames
   * @param disconnectedAlertText the text of the disconnected alert when the camera isn't connected
   *     to NetworkTables
   */
  private record CameraStrings(
      String logKey,
      String aprilTagsLogKey,
      String objDetectLogKey,
      String sendingFramesLogKey,
      String updatePoseCountLogKey,
      String rejectedPoseCountLogKey,
      String cyclesWithNoResultsLogKey,
      String notPublishingAlertText,
      String disconnectedAlertText) {

    /**
     * Returns the strings for the camera at the specified location.
     *
     * @param location the camera's location (e.g., "BR"), as specified in its CameraConfig
     * @return the strings for the camera
     */
    static CameraStrings forCamera(String location) {
      String logKey = SUBSYSTEM_NAME + "/" + location;
      return new CameraStrings(
          logKey,
          logKey + "/AprilTags",
          logKey + "/ObjDetect",
          logKey + "/sending frames",
          logKey + "/UpdatePoseCount",
          logKey + "/RejectedPoseCount",
          logKey + "/CyclesWithNoResults",
          "camera " + location + " connected to NT but not publishing frames",
          "camera " + location + " disconnected from NT");
    }
  }
}
