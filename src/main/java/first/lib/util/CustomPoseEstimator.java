package first.lib.util;

import com.ctre.phoenix6.Utils;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public interface CustomPoseEstimator {
  /**
   * Returns the pose as determined by the custom pose estimator of the robot, in WPILib's field
   * coordinate system (from 2027, the origin is the center of the field, and the positive x axis
   * points toward the blue alliance wall). Zero degrees is aligned to the positive x axis and
   * increases in the CCW direction.
   *
   * @return the pose as determined by the custom pose estimator of the robot
   */
  Pose2d getCustomEstimatedPose();

  /**
   * Return the custom pose at a given timestamp, if the buffer is not empty.
   *
   * @param timestampSeconds The pose's timestamp, in the timebase of AdvantageKit's timestamps
   *     (WPILib's monotonic clock), which from 2027 is also the timebase of {@link
   *     Utils#getCurrentTimeSeconds}.
   * @return The pose at the given timestamp (or Optional.empty() if the buffer is empty).
   */
  Optional<Pose2d> samplePoseAt(double timestamp);

  /**
   * Sets the custom pose estimator of the robot to the specified pose. This method should only be
   * invoked when the rotation of the robot is known (e.g., at the start of an autonomous path). The
   * pose is in WPILib's field coordinate system (from 2027, the origin is the center of the field,
   * and the positive x axis points toward the blue alliance wall). Zero degrees is aligned to the
   * positive x axis and increases in the CCW direction.
   *
   * @param pose the specified pose to which is set the odometry
   */
  void resetCustomPose(Pose2d pose);

  /**
   * Adds a vision measurement to the Kalman Filter for the custom pose estimator. This will correct
   * the odometry pose estimate while still accounting for measurement noise.
   *
   * @param visionRobotPoseMeters The pose of the robot as measured by the vision camera.
   * @param timestampSeconds The timestamp of the vision measurement in seconds, in the timebase of
   *     AdvantageKit's timestamps (WPILib's monotonic clock), which from 2027 is also the timebase
   *     of {@link Utils#getCurrentTimeSeconds}.
   * @param visionMeasurementStdDevs Standard deviations of the vision pose measurement (x position
   *     in meters, y position in meters, and heading in radians). Increase these numbers to trust
   *     the vision pose measurement less.
   */
  void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs);
}
