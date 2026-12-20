package first.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.lib.util.FieldFlipping.Symmetry;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class FieldFlippingTest {
  private static final double EPSILON = 1e-9;
  private static final double LENGTH = 16.0;
  private static final double WIDTH = 8.0;

  @Test
  void rotationalSymmetryTurnsTheFieldAboutItsCenter() {
    Translation2d flipped =
        FieldFlipping.flip(new Translation2d(1.0, 2.0), Symmetry.ROTATIONAL, LENGTH, WIDTH);
    assertEquals(15.0, flipped.getX(), EPSILON);
    assertEquals(6.0, flipped.getY(), EPSILON);

    // facing the red alliance's wall becomes facing the blue alliance's wall; facing left, right
    assertEquals(
        180.0,
        Math.abs(FieldFlipping.flip(Rotation2d.ZERO, Symmetry.ROTATIONAL).getDegrees()),
        EPSILON);
    assertEquals(
        -90.0, FieldFlipping.flip(Rotation2d.CCW_90DEG, Symmetry.ROTATIONAL).getDegrees(), EPSILON);
  }

  @Test
  void mirroredSymmetryReflectsTheFieldAcrossItsCenterLine() {
    Translation2d flipped =
        FieldFlipping.flip(new Translation2d(1.0, 2.0), Symmetry.MIRRORED, LENGTH, WIDTH);
    assertEquals(15.0, flipped.getX(), EPSILON);
    assertEquals(2.0, flipped.getY(), EPSILON);

    // facing the red alliance's wall becomes facing the blue alliance's wall; facing left stays
    assertEquals(
        180.0,
        Math.abs(FieldFlipping.flip(Rotation2d.ZERO, Symmetry.MIRRORED).getDegrees()),
        EPSILON);
    assertEquals(
        90.0, FieldFlipping.flip(Rotation2d.CCW_90DEG, Symmetry.MIRRORED).getDegrees(), EPSILON);
  }

  @Test
  void flippingTwiceGivesBackTheOriginal() {
    Pose2d pose = new Pose2d(3.2, 1.7, Rotation2d.fromDegrees(37.0));
    Pose2d twice = FieldFlipping.flip(FieldFlipping.flip(pose));
    assertEquals(pose.getX(), twice.getX(), EPSILON);
    assertEquals(pose.getY(), twice.getY(), EPSILON);
    assertEquals(pose.getRotation().getDegrees(), twice.getRotation().getDegrees(), EPSILON);
  }

  @Test
  void theSeasonsFieldIsFlippedAboutItsCenter() {
    Translation2d center =
        new Translation2d(FieldConstants.fieldLength / 2.0, FieldConstants.fieldWidth / 2.0);
    Translation2d flipped = FieldFlipping.flip(center);
    assertEquals(center.getX(), flipped.getX(), EPSILON);
    assertEquals(center.getY(), flipped.getY(), EPSILON);
  }
}
