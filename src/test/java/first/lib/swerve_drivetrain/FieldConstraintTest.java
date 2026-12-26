package first.lib.swerve_drivetrain;

import static first.lib.swerve_drivetrain.SwerveDrivetrainConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;

import first.lib.swerve_drivetrain.FieldConstraint.Correction;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class FieldConstraintTest {
  private static final double EPSILON = 1e-9;

  // the origin is the center of the field; so, the walls are at x = ±8 m and y = ±4 m
  private static final double FIELD_LENGTH = 16.0;
  private static final double FIELD_WIDTH = 8.0;

  // a robot 0.8 m long and 0.6 m wide, with bumpers
  private static final FieldConstraint CONSTRAINT =
      new FieldConstraint(
          0.8,
          0.6,
          FIELD_LENGTH,
          FIELD_WIDTH,
          CONSTRAIN_POSE_TO_FIELD_DEADBAND_METERS,
          CONSTRAIN_POSE_TO_FIELD_MAX_ERROR_METERS);

  @Test
  void aRobotOnTheFieldIsLeftWhereItIs() {
    Pose2d pose = new Pose2d(1.0, -1.0, Rotation2d.fromDegrees(30.0));

    assertEquals(0.0, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(pose, CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotPastAWallIsMovedBackUntilItsBumpersTouchTheWall() {
    // facing along the field, the front and back bumpers are 0.4 m from the center
    Pose2d pose = new Pose2d(-7.9, 0.0, Rotation2d.ZERO);

    assertEquals(0.3, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(new Pose2d(-7.6, 0.0, Rotation2d.ZERO), CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotFacingAcrossTheFieldIsHalfItsWidthFromTheEndWalls() {
    Pose2d pose = new Pose2d(FIELD_LENGTH / 2.0, 0.0, Rotation2d.CCW_90DEG);

    assertPosesEqual(
        new Pose2d(FIELD_LENGTH / 2.0 - 0.3, 0.0, Rotation2d.CCW_90DEG),
        CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotAtAnAngleTakesUpMoreRoom() {
    // at 45 degrees, the corners stick out: (0.4 + 0.3) * cos(45 degrees) from the center
    Rotation2d heading = Rotation2d.fromDegrees(45.0);
    double halfExtent = 0.7 * Math.cos(Math.toRadians(45.0));
    Pose2d pose = new Pose2d(-5.0, -3.8, heading);

    assertEquals(halfExtent - 0.2, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(new Pose2d(-5.0, -4.0 + halfExtent, heading), CONSTRAINT.constrain(pose));
  }

  @Test
  void theDistanceOutsideTheFieldIsAlongTheAxisThatIsFarthestOut() {
    // in a corner, 0.1 m past the end wall and 0.2 m past the side wall
    Pose2d pose = new Pose2d(-7.7, -3.9, Rotation2d.ZERO);

    assertEquals(0.2, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(new Pose2d(-7.6, -3.7, Rotation2d.ZERO), CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotWithoutDimensionsIsAPoint() {
    FieldConstraint point =
        new FieldConstraint(
            0.0,
            0.0,
            FIELD_LENGTH,
            FIELD_WIDTH,
            CONSTRAIN_POSE_TO_FIELD_DEADBAND_METERS,
            CONSTRAIN_POSE_TO_FIELD_MAX_ERROR_METERS);
    Pose2d pose = new Pose2d(-8.1, 5.0, Rotation2d.fromDegrees(45.0));

    assertEquals(1.0, point.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(
        new Pose2d(-FIELD_LENGTH / 2.0, FIELD_WIDTH / 2.0, Rotation2d.fromDegrees(45.0)),
        point.constrain(pose));
  }

  @Test
  void aRobotOnTheFieldOrWithinTheDeadbandIsLeftWhereItIs() {
    double deadband = CONSTRAIN_POSE_TO_FIELD_DEADBAND_METERS;

    assertEquals(Correction.NONE, CONSTRAINT.getCorrection(0.0));
    assertEquals(Correction.NONE, CONSTRAINT.getCorrection(deadband / 2.0));
    // resetting the pose discards vision's corrections, so a robot pressed against a wall, just
    // past it, isn't moved every iteration
    assertEquals(Correction.NONE, CONSTRAINT.getCorrection(deadband));
  }

  @Test
  void aRobotSlightlyOffTheFieldIsMovedBackOntoIt() {
    double deadband = CONSTRAIN_POSE_TO_FIELD_DEADBAND_METERS;
    double max = CONSTRAIN_POSE_TO_FIELD_MAX_ERROR_METERS;

    assertEquals(Correction.MOVE_ONTO_FIELD, CONSTRAINT.getCorrection(deadband + 0.01));
    assertEquals(Correction.MOVE_ONTO_FIELD, CONSTRAINT.getCorrection(max / 2.0));
    assertEquals(Correction.MOVE_ONTO_FIELD, CONSTRAINT.getCorrection(max));
  }

  @Test
  void aRobotFarOffTheFieldIsLeftForVisionToCorrect() {
    double max = CONSTRAIN_POSE_TO_FIELD_MAX_ERROR_METERS;

    // that far off, the odometry is corrupt; moving the pose to the wall would discard an estimate
    // that vision can still recover
    assertEquals(Correction.TOO_FAR_TO_CORRECT, CONSTRAINT.getCorrection(max + 0.01));
    assertEquals(Correction.TOO_FAR_TO_CORRECT, CONSTRAINT.getCorrection(5.0));
  }

  @Test
  void aPoseHalfAMeterPastTheWallIsMovedBackSoTheBumpersTouchIt() {
    // facing along the field, the bumpers are 0.4 m in front of and behind the center
    Pose2d pose = new Pose2d(-8.1, 0.0, Rotation2d.ZERO);
    double distance = CONSTRAINT.getDistanceOutsideField(pose);

    assertEquals(0.5, distance, EPSILON);
    assertEquals(Correction.MOVE_ONTO_FIELD, CONSTRAINT.getCorrection(distance));
    assertPosesEqual(new Pose2d(-7.6, 0.0, Rotation2d.ZERO), CONSTRAINT.constrain(pose));
  }

  private static void assertPosesEqual(Pose2d expected, Pose2d actual) {
    assertEquals(expected.getX(), actual.getX(), EPSILON, "x");
    assertEquals(expected.getY(), actual.getY(), EPSILON, "y");
    assertEquals(
        expected.getRotation().getDegrees(), actual.getRotation().getDegrees(), EPSILON, "heading");
  }
}
