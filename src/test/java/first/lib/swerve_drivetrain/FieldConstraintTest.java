package first.lib.swerve_drivetrain;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class FieldConstraintTest {
  private static final double EPSILON = 1e-9;

  private static final double FIELD_LENGTH = 16.0;
  private static final double FIELD_WIDTH = 8.0;

  // a robot 0.8 m long and 0.6 m wide, with bumpers
  private static final FieldConstraint CONSTRAINT =
      new FieldConstraint(0.8, 0.6, FIELD_LENGTH, FIELD_WIDTH);

  @Test
  void aRobotOnTheFieldIsLeftWhereItIs() {
    Pose2d pose = new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(30.0));

    assertEquals(0.0, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(pose, CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotPastAWallIsMovedBackUntilItsBumpersTouchTheWall() {
    // facing along the field, the front and back bumpers are 0.4 m from the center
    Pose2d pose = new Pose2d(0.1, 4.0, Rotation2d.ZERO);

    assertEquals(0.3, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(new Pose2d(0.4, 4.0, Rotation2d.ZERO), CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotFacingAcrossTheFieldIsHalfItsWidthFromTheEndWalls() {
    Pose2d pose = new Pose2d(FIELD_LENGTH, 4.0, Rotation2d.CCW_90DEG);

    assertPosesEqual(
        new Pose2d(FIELD_LENGTH - 0.3, 4.0, Rotation2d.CCW_90DEG), CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotAtAnAngleTakesUpMoreRoom() {
    // at 45 degrees, the corners stick out: (0.4 + 0.3) * cos(45 degrees) from the center
    Rotation2d heading = Rotation2d.fromDegrees(45.0);
    double halfExtent = 0.7 * Math.cos(Math.toRadians(45.0));
    Pose2d pose = new Pose2d(3.0, 0.2, heading);

    assertEquals(halfExtent - 0.2, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(new Pose2d(3.0, halfExtent, heading), CONSTRAINT.constrain(pose));
  }

  @Test
  void theDistanceOutsideTheFieldIsAlongTheAxisThatIsFarthestOut() {
    // in a corner, 0.1 m past the end wall and 0.2 m past the side wall
    Pose2d pose = new Pose2d(0.3, 0.1, Rotation2d.ZERO);

    assertEquals(0.2, CONSTRAINT.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(new Pose2d(0.4, 0.3, Rotation2d.ZERO), CONSTRAINT.constrain(pose));
  }

  @Test
  void aRobotWithoutDimensionsIsAPoint() {
    FieldConstraint point = new FieldConstraint(0.0, 0.0, FIELD_LENGTH, FIELD_WIDTH);
    Pose2d pose = new Pose2d(-0.1, 9.0, Rotation2d.fromDegrees(45.0));

    assertEquals(1.0, point.getDistanceOutsideField(pose), EPSILON);
    assertPosesEqual(
        new Pose2d(0.0, FIELD_WIDTH, Rotation2d.fromDegrees(45.0)), point.constrain(pose));
  }

  private static void assertPosesEqual(Pose2d expected, Pose2d actual) {
    assertEquals(expected.getX(), actual.getX(), EPSILON, "x");
    assertEquals(expected.getY(), actual.getY(), EPSILON, "y");
    assertEquals(
        expected.getRotation().getDegrees(), actual.getRotation().getDegrees(), EPSILON, "heading");
  }
}
