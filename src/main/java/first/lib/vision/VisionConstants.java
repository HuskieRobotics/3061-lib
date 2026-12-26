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

  // a single-tag pose's ambiguity must be less than this value for the pose to be considered valid.
  // For a single tag, Northstar finds two poses that fit the tag, and VisionIONorthstar reports the
  // chosen pose's reprojection error (in pixels) as its ambiguity; so, this is a reprojection
  // error.
  public static final double AMBIGUITY_THRESHOLD = 0.5;

  // For a single tag, VisionIONorthstar chooses between the two poses that fit the tag only if one
  // pose's reprojection error is less than this fraction of the other's; otherwise, the frame is
  // too ambiguous to use, and it is dropped. This is a ratio, unlike AMBIGUITY_THRESHOLD.
  public static final double SINGLE_TAG_SOLUTION_ERROR_RATIO = 0.5;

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

  /**
   * The smallest reprojection error, in pixels, used when calculating the standard deviations to
   * pass to the pose estimator. The standard deviations are proportional to the reprojection error;
   * so, without this floor, an observation that fit its tags perfectly would have standard
   * deviations of zero, and the pose estimator would treat it as exact. (Single-tag observations
   * have a similar floor: 0.1 is added to their ambiguity.)
   *
   * <p>This is just below the smallest reprojection error of the 83,850 multi-tag observations in
   * three matches at the October 2026 Roboteer Rumble (0.108 pixels; the median was 0.54); so, it
   * only affects observations that fit their tags implausibly well.
   */
  public static final double MIN_REPROJECTION_ERROR_PIXELS = 0.1;

  // the coefficient from which the standard deviation for the x and y components is initiated
  public static final double X_Y_STD_DEV_COEFFICIENT = 0.08;

  // the coefficient from which the standard deviation for the theta component is initiated (only
  // used with multi-tag estimation)
  public static final double THETA_STD_DEV_COEFFICIENT = 0.1;

  // the minimum confidence for a coral detection to be considered valid
  public static final double OBJECT_DETECT_CONFIDENCE_THRESHOLD = 0.80;
}
