package first.lib.vision;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;
import org.wpilib.math.geometry.Pose3d;

/**
 * The hardware abstraction interface for a PhotonVision-based co-processor that provides
 * PhotonPipelineResult objects. There is a one-to-one relationship between each VisionIO object and
 * each co-processor (e.g., Raspberry Pi) running PhotonVision.
 *
 * <p>In the future, this interface may be further abstracted to not be coupled to PhotonVision.
 * Currently, the abstraction is used to simulate vision.
 */
@GenerateBlank
public interface VisionIO {
  @AutoLog
  public static class VisionIOInputs {
    boolean connected = false;
    boolean receivingFrames = false;
    // false if the coprocessor reports that its clock isn't synced to the robot's, in which case
    // its timestamps may be off by tens of milliseconds; only Northstar reports this (PhotonCamera
    // raises its own alert)
    boolean timeSynced = true;
    // how far off NetworkTables' sync of the coprocessor's clock to the robot's is, as the
    // coprocessor last measured it; only Northstar reports this
    double timeSyncCorrectionSecs = 0.0;
    PoseObservation[] poseObservations = new PoseObservation[0];
    double cpuPower = 0.0;
    double gpuPower = 0.0;
    double anePower = 0.0;
    String thermalPressure = "";
  }

  @AutoLog
  class AprilTagVisionIOInputs {
    public double[] timestamps = new double[] {};
    public double[][] frames = new double[][] {};
    public long fps = 0;
  }

  @AutoLog
  class ObjDetectVisionIOInputs {
    public double[] timestamps = new double[] {};
    public double[][] frames = new double[][] {};
    public long fps = 0;
  }

  /** Represents a robot pose sample used for pose estimation. */
  public static record PoseObservation(
      double timestamp,
      Pose3d cameraPose,
      double latencySecs,
      double averageAmbiguity,
      double reprojectionError,
      long tagsSeenBitMap,
      int numTags,
      double averageTagDistance,
      PoseObservationType type) {}

  public enum PoseObservationType {
    SINGLE_TAG,
    MULTI_TAG
  }

  /**
   * Updates the set of loggable inputs for AprilTag data.
   *
   * @param inputs the inputs to update
   * @param aprilTagInputs the AprilTagVisionIOInputs object to update with the latest data
   * @param objDetectInputs the ObjDetectVisionIOInputs object to update with the latest data
   */
  void updateInputs(
      VisionIOInputs inputs,
      AprilTagVisionIOInputs aprilTagInputs,
      ObjDetectVisionIOInputs objDetectInputs);

  void setRecording(boolean active);

  void setThrottleFps(double fps);
}
