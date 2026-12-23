package first.lib.swerve_drivetrain;

import org.wpilib.math.geometry.Pose2d;

/**
 * Keeps the robot's estimated pose on the field.
 *
 * <p>The pose is the center of the robot, but it is the bumpers that meet the field's walls. So,
 * the entire robot, not just its center, is kept on the field: the center is kept at least half of
 * the robot's footprint, at its current heading, away from each wall. This assumes that the bumpers
 * are centered on the robot. A robot whose dimensions aren't specified (i.e., are zero) is treated
 * as a point, which constrains only its center.
 */
final class FieldConstraint {
  private final double halfRobotLengthMeters;
  private final double halfRobotWidthMeters;
  private final double fieldLengthMeters;
  private final double fieldWidthMeters;

  /**
   * Creates a constraint that keeps a robot of the specified size on a field of the specified size.
   *
   * @param robotLengthMeters the length of the robot, with bumpers, along its forward direction
   * @param robotWidthMeters the width of the robot, with bumpers, across its forward direction
   * @param fieldLengthMeters the length of the field, along its x axis
   * @param fieldWidthMeters the width of the field, along its y axis
   */
  FieldConstraint(
      double robotLengthMeters,
      double robotWidthMeters,
      double fieldLengthMeters,
      double fieldWidthMeters) {
    this.halfRobotLengthMeters = robotLengthMeters / 2.0;
    this.halfRobotWidthMeters = robotWidthMeters / 2.0;
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
  }

  /**
   * Returns the pose nearest to the specified pose at which the entire robot is on the field, at
   * the same heading. If the robot is already on the field, the pose is returned unchanged.
   *
   * @param pose the robot's pose
   * @return the nearest pose at which the entire robot is on the field
   */
  Pose2d constrain(Pose2d pose) {
    double halfExtentX = this.getHalfExtentX(pose);
    double halfExtentY = this.getHalfExtentY(pose);
    return new Pose2d(
        Math.clamp(pose.getX(), halfExtentX, this.fieldLengthMeters - halfExtentX),
        Math.clamp(pose.getY(), halfExtentY, this.fieldWidthMeters - halfExtentY),
        pose.getRotation());
  }

  /**
   * Returns how far the robot extends past the field's boundary along whichever of the field's axes
   * it extends farther.
   *
   * @param pose the robot's pose
   * @return how far the robot extends past the field's boundary, in meters; 0 if it is on the field
   */
  double getDistanceOutsideField(Pose2d pose) {
    Pose2d constrained = this.constrain(pose);
    return Math.max(
        Math.abs(pose.getX() - constrained.getX()), Math.abs(pose.getY() - constrained.getY()));
  }

  /**
   * Returns half of the extent of the robot's footprint along the field's x axis. For a rectangle
   * rotated by theta, that's (length * |cos(theta)| + width * |sin(theta)|) / 2.
   */
  private double getHalfExtentX(Pose2d pose) {
    return this.halfRobotLengthMeters * Math.abs(pose.getRotation().getCos())
        + this.halfRobotWidthMeters * Math.abs(pose.getRotation().getSin());
  }

  /**
   * Returns half of the extent of the robot's footprint along the field's y axis. For a rectangle
   * rotated by theta, that's (length * |sin(theta)| + width * |cos(theta)|) / 2.
   */
  private double getHalfExtentY(Pose2d pose) {
    return this.halfRobotLengthMeters * Math.abs(pose.getRotation().getSin())
        + this.halfRobotWidthMeters * Math.abs(pose.getRotation().getCos());
  }
}
