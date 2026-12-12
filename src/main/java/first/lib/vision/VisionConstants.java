package first.lib.vision;

public final class VisionConstants {
  private static final String CONSTRUCTOR_EXCEPTION = "constant class";

  private VisionConstants() {
    throw new IllegalStateException(CONSTRUCTOR_EXCEPTION);
  }

  public static final String SUBSYSTEM_NAME = "Vision";

  public static final boolean ENABLE_POSE_PERSISTENCE_LOGGING = false;

  // collecting observations to calibrate the robot-to-camera transforms; see
  // CameraTransformCalibrator
  public static final double CAMERA_CALIBRATION_DURATION_SECS = 5.0;
  public static final double CAMERA_CALIBRATION_MAX_TRANSLATION_OUTLIER_METERS = 0.05;
  public static final double CAMERA_CALIBRATION_MAX_ROTATION_OUTLIER_DEGREES = 5.0;

  // an accepted pose must be within this many seconds of the current time in order to qualify for
  // resetting the robot's pose with the reset pose to vision command
  public static final double BEST_POSE_TIME_THRESHOLD_SECS = 0.5;

  // AprilTags that were seen more than this many seconds ago are considered stale and are not
  // logged
  public static final double TAG_LOG_TIME_SECS = 0.1;

  // Vision poses that were estimated more than this many seconds ago are considered stale and are
  // not logged
  public static final double POSE_LOG_TIME_SECS = 0.1;

  // the pose ambiguity must be less than this value for the target to be considered valid
  public static final double AMBIGUITY_THRESHOLD = 0.5;

  // the maximum difference, in degrees, between the robot's current rotation and the rotation
  // calculated from the vision target for the pose to be considered valid
  public static final double ROTATION_THRESHOLD_DEGREES = 10.0;

  // the reprojection error must be less than this value for the target to be considered valid
  public static final double REPROJECTION_ERROR_THRESHOLD = 5.0;

  // the maximum error in the z component of the robot's pose for the pose to be considered valid
  // (assumes that the robot is always on the carpet)
  public static final double MAX_Z_ERROR_METERS = 0.5;

  // the maximum distance off the field for the robot's pose for the pose to be considered valid
  public static final double FIELD_BORDER_MARGIN_METERS = 0.5;

  // this factor is applied to the pose ambiguity when calculating the standard deviation to pass to
  // the pose estimator (only used with single-tag estimation)
  public static final double AMBIGUITY_SCALE_FACTOR = 5.0;

  // this factor is applied to the pose reprojection error when calculating the standard deviation
  // to pass to the pose estimator (only used with multi-tag estimation)
  public static final double REPROJECTION_ERROR_SCALE_FACTOR = 3.33;

  // the coefficient from which the standard deviation for the x and y components is initiated
  public static final double X_Y_STD_DEV_COEFFICIENT = 0.08;

  // the coefficient from which the standard deviation for the theta component is initiated (only
  // used with multi-tag estimation)
  public static final double THETA_STD_DEV_COEFFICIENT = 0.1;

  // the average error in pixels for the simulated PhotonVision camera
  public static final double SIM_AVERAGE_ERROR_PIXELS = 0.1;

  // the standard deviation of the error in pixels for the simulated PhotonVision camera
  public static final double SIM_ERROR_STD_DEV_PIXELS = 0.05;

  // The following are the defaults for simulated Northstar cameras; refer to VisionIONorthstarSim.

  // the horizontal field of view of a simulated Northstar camera; the principal point is assumed to
  // be at the center of the image and the pixels square (the Basler cameras calibrate to a focal
  // length of about 1235 pixels at a width of 1920 pixels, which is about 75 degrees)
  public static final double SIM_NORTHSTAR_HORIZONTAL_FOV_DEGREES = 75.0;

  // the rate at which a simulated Northstar camera captures and processes frames
  public static final double SIM_NORTHSTAR_FPS = 50.0;

  // the time from when a simulated Northstar camera captures a frame until the robot receives it
  public static final double SIM_NORTHSTAR_LATENCY_MEAN_SECS = 0.035;
  public static final double SIM_NORTHSTAR_LATENCY_STD_DEV_SECS = 0.005;

  // the probability that a simulated Northstar camera drops a frame
  public static final double SIM_NORTHSTAR_DROPPED_FRAME_PROBABILITY = 0.02;

  // the standard deviation, in meters, of the noise added to each axis of the camera's position is
  // this coefficient multiplied by the square of the average distance to the tags, divided by the
  // number of tags
  public static final double SIM_NORTHSTAR_TRANSLATION_STD_DEV_COEFFICIENT = 0.005;

  // the standard deviation, in radians, of the noise added to each axis of the camera's rotation is
  // this coefficient multiplied by the average distance to the tags, divided by the number of tags
  public static final double SIM_NORTHSTAR_ROTATION_STD_DEV_COEFFICIENT = 0.005;

  // the typical reprojection error, in pixels, of a camera pose solved by a simulated Northstar
  // camera; noisier frames have proportionally larger errors (the coefficients above are what
  // OpenCV's single-tag solver produces with enough pixel noise to cause this reprojection error)
  public static final double SIM_NORTHSTAR_REPROJECTION_ERROR_PIXELS = 0.2;

  // the probability that a simulated Northstar camera reports a wildly incorrect pose (e.g., due to
  // a reflection); useful for testing how outliers are rejected
  public static final double SIM_NORTHSTAR_OUTLIER_PROBABILITY = 0.0;

  // a simulated Northstar camera only detects tags that are within this distance and that it views
  // at no more than this angle from straight on
  public static final double SIM_NORTHSTAR_MAX_TAG_DISTANCE_METERS = 7.0;
  public static final double SIM_NORTHSTAR_MAX_TAG_VIEWING_ANGLE_DEGREES = 75.0;

  // the minimum confidence for a coral detection to be considered valid
  public static final double OBJECT_DETECT_CONFIDENCE_THRESHOLD = 0.80;

  // the maximum allowable difference between a timestamp and the current timestamp if the timestamp
  // is in the future
  public static final double MAX_TIMESTAMP_FUTURE_DELTA = 0.1; // seconds
}
