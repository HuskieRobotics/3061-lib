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
 *
 * <p>The origin of WPILib's field coordinate system is the center of the field (from 2027); so, the
 * field's walls are at x = ±length / 2 and y = ±width / 2.
 *
 * <p>Only small excursions are corrected; refer to getCorrection.
 */
final class FieldConstraint {
  /** What to do about the estimated pose, based on how far the robot extends past the field. */
  enum Correction {
    /** The robot is on the field, or so close to it that moving it isn't worth a reset. */
    NONE,
    /**
     * The robot is slightly off the field, as wheel slip can cause; move it back onto the field.
     */
    MOVE_ONTO_FIELD,
    /** The robot is too far off the field for slip to explain; leave it for vision to correct. */
    TOO_FAR_TO_CORRECT
  }

  private final double halfRobotLengthMeters;
  private final double halfRobotWidthMeters;
  private final double fieldLengthMeters;
  private final double fieldWidthMeters;
  private final double deadbandMeters;
  private final double maxCorrectionMeters;

  /**
   * Creates a constraint that keeps a robot of the specified size on a field of the specified size.
   *
   * @param robotLengthMeters the length of the robot, with bumpers, along its forward direction
   * @param robotWidthMeters the width of the robot, with bumpers, across its forward direction
   * @param fieldLengthMeters the length of the field, along its x axis
   * @param fieldWidthMeters the width of the field, along its y axis
   * @param deadbandMeters how far past the field the robot can extend without being moved back
   * @param maxCorrectionMeters how far past the field the robot can extend and still be moved back
   */
  FieldConstraint(
      double robotLengthMeters,
      double robotWidthMeters,
      double fieldLengthMeters,
      double fieldWidthMeters,
      double deadbandMeters,
      double maxCorrectionMeters) {
    this.halfRobotLengthMeters = robotLengthMeters / 2.0;
    this.halfRobotWidthMeters = robotWidthMeters / 2.0;
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
    this.deadbandMeters = deadbandMeters;
    this.maxCorrectionMeters = maxCorrectionMeters;
  }

  /**
   * Returns what to do about a robot that extends the specified distance past the field.
   *
   * <p>Only small excursions are corrected. A pose that is far off of the field is the result of
   * corrupt odometry rather than slip, and moving it onto the field would pin the robot to a wall
   * or a corner and discard an estimate that vision can still recover. Moving the pose also clears
   * the pose estimator's buffered odometry samples and accumulated vision corrections; so, the
   * deadband keeps the pose from being reset on every iteration while the robot is pressed against
   * a wall.
   *
   * @param distanceOutsideFieldMeters how far the robot extends past the field; refer to
   *     getDistanceOutsideField
   * @return what to do about the robot's estimated pose
   */
  Correction getCorrection(double distanceOutsideFieldMeters) {
    if (distanceOutsideFieldMeters > this.maxCorrectionMeters) {
      return Correction.TOO_FAR_TO_CORRECT;
    }
    if (distanceOutsideFieldMeters > this.deadbandMeters) {
      return Correction.MOVE_ONTO_FIELD;
    }
    return Correction.NONE;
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
        Math.clamp(
            pose.getX(),
            -this.fieldLengthMeters / 2.0 + halfExtentX,
            this.fieldLengthMeters / 2.0 - halfExtentX),
        Math.clamp(
            pose.getY(),
            -this.fieldWidthMeters / 2.0 + halfExtentY,
            this.fieldWidthMeters / 2.0 - halfExtentY),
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
