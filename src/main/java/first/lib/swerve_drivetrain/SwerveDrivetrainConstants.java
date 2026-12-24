package first.lib.swerve_drivetrain;

import org.wpilib.math.util.UnitConversions;

public class SwerveDrivetrainConstants {

  private static final String CONSTRUCTOR_EXCEPTION = "constant class";

  private SwerveDrivetrainConstants() {
    throw new IllegalStateException(CONSTRUCTOR_EXCEPTION);
  }

  public static final String SUBSYSTEM_NAME = "Drivetrain";

  public static final double DEMO_MODE_MAX_VELOCITY_MPS = 0.5;

  public static final double TILT_THRESHOLD_DEG = 5.0;
  public static final double UNTILT_VELOCITY_MPS = 0.5;

  /**
   * Skid ratio at or above which the modules are considered to be slipping and their distances are
   * corrected before being integrated. Correcting when nothing is slipping is not free: the
   * correction keeps the smallest of four noisy translations, which biases the distance low, so
   * this must stay above 1.0. Chosen from two logs: while the robot was pinned against the hub,
   * odometry drifted 0.052 m/s at 2.0, 0.054 m/s at 3.0 and 0.064 m/s at 4.0; during ordinary
   * driving, where uncorrected odometry matched vision, the correction shortened the distance
   * traveled by 1.8% at 2.0, 0.8% at 3.0 and 0.6% at 4.0.
   */
  public static final double SKID_RATIO_THRESHOLD = 3.0;

  /**
   * Translational speed, in meters per second, that the fastest module must exceed before the skid
   * ratio is computed. Below this, the ratio is dominated by noise and the distance that the
   * correction could affect is negligible.
   */
  public static final double SKID_RATIO_MIN_TRANSLATION_MPS = 0.25;

  public static final double SYSTEM_TEST_VELOCITY_TOLERANCE_MPS = 0.25;
  public static final double SYSTEM_TEST_ANGLE_TOLERANCE_ROT =
      UnitConversions.degreesToRotations(10.0);

  /**
   * Duration, in seconds, of odometry samples that the queues fed by CTRE's odometry thread can
   * hold. The queues are drained once per iteration, so this must exceed the longest expected loop
   * overrun or samples will be discarded. At the default 250 Hz odometry frequency, 0.5 s is 125
   * samples.
   */
  public static final double ODOMETRY_QUEUE_CAPACITY_SECONDS = 0.5;

  /**
   * Multiplier applied to the robot's maximum velocity and maximum angular velocity when validating
   * the wheel distance and yaw deltas of an odometry sample. Wheel slip lets a wheel travel faster
   * than the chassis, so this must be greater than 1.0 to avoid rejecting valid samples.
   */
  public static final double ODOMETRY_MAX_DELTA_SCALAR = 3.0;

  /**
   * Minimum wheel distance delta, in meters, that is always considered valid regardless of the
   * elapsed time between samples. This keeps encoder quantization and timestamp jitter from
   * rejecting valid samples when the elapsed time is very small.
   */
  public static final double ODOMETRY_MIN_WHEEL_DELTA_METERS = 0.05;

  /**
   * Minimum change in the gyro's yaw, in degrees, that is always considered valid regardless of the
   * elapsed time between samples. The counterpart to ODOMETRY_MIN_WHEEL_DELTA_METERS: it keeps
   * timestamp jitter from rejecting valid samples when the elapsed time is very small.
   *
   * <p>Otherwise, a sample's change in yaw is limited to the robot's maximum angular velocity times
   * ODOMETRY_MAX_DELTA_SCALAR times the elapsed time. At the default 250 Hz odometry frequency, the
   * samples are 4 ms apart, and that limit equals this minimum for a robot whose maximum angular
   * velocity is 625 deg/s (with the current values of these constants). For a faster robot, the
   * elapsed-time limit is larger, so this minimum applies only when samples are closer together
   * than usual or a timestamp stalls. For a slower robot, this minimum is the limit between most
   * samples. Either way, the limit is at least ODOMETRY_MAX_DELTA_SCALAR times as far as the robot
   * can turn between samples.
   */
  public static final double ODOMETRY_MIN_YAW_DELTA_DEG = 7.5;

  /**
   * Maximum distance, in meters, that the robot (including its bumpers) may extend past the field's
   * boundary before its pose is no longer constrained back onto the field. Small excursions are
   * caused by wheel slip and are worth correcting. Larger excursions indicate corrupt odometry;
   * pinning the pose to the field boundary in that case would destroy an otherwise recoverable
   * estimate.
   */
  public static final double CONSTRAIN_POSE_TO_FIELD_MAX_ERROR_METERS = 1.0;

  /**
   * Distance, in meters, that the robot (including its bumpers) must extend past the field's
   * boundary before its pose is constrained back onto the field. Resetting the pose clears the pose
   * estimator's vision corrections, so this deadband avoids resetting the pose on every loop
   * iteration while the robot is pressed against a wall.
   */
  public static final double CONSTRAIN_POSE_TO_FIELD_DEADBAND_METERS = 0.05;

  public enum SysIDCharacterizationMode {
    TRANSLATION_VOLTS,
    TRANSLATION_CURRENT,
    STEER_VOLTS,
    STEER_CURRENT,
    ROTATION_VOLTS
  }
}
