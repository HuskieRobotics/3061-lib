package first.lib.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.lib.util.FieldFlipping.Symmetry;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class FieldFlippingTest {
  private static final double EPSILON = 1e-9;

  @Test
  void rotationalSymmetryTurnsTheFieldAboutItsCenter() {
    // the origin is the center of the field
    Translation2d flipped = FieldFlipping.flip(new Translation2d(7.0, 2.0), Symmetry.ROTATIONAL);
    assertEquals(-7.0, flipped.getX(), EPSILON);
    assertEquals(-2.0, flipped.getY(), EPSILON);

    // facing the blue alliance's wall becomes facing the red alliance's wall; facing left, right
    assertEquals(
        180.0,
        Math.abs(FieldFlipping.flip(Rotation2d.ZERO, Symmetry.ROTATIONAL).getDegrees()),
        EPSILON);
    assertEquals(
        -90.0, FieldFlipping.flip(Rotation2d.CCW_90DEG, Symmetry.ROTATIONAL).getDegrees(), EPSILON);
  }

  @Test
  void mirroredSymmetryReflectsTheFieldAcrossItsCenterLine() {
    Translation2d flipped = FieldFlipping.flip(new Translation2d(7.0, 2.0), Symmetry.MIRRORED);
    assertEquals(-7.0, flipped.getX(), EPSILON);
    assertEquals(2.0, flipped.getY(), EPSILON);

    // facing the blue alliance's wall becomes facing the red alliance's wall; facing left stays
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
  void thePathLibrariesFlipPosesAsThisClassDoes() {
    FieldFlipping.configurePathLibraries();
    Pose2d pose = new Pose2d(5.27, 1.03, Rotation2d.fromDegrees(170.0));
    Pose2d expected = FieldFlipping.flip(pose);

    for (Pose2d flipped :
        new Pose2d[] {
          com.pathplanner.lib.util.FlippingUtil.flipFieldPose(pose),
          bline.field.FlippingUtil.flipFieldPose(pose)
        }) {
      assertEquals(expected.getX(), flipped.getX(), EPSILON);
      assertEquals(expected.getY(), flipped.getY(), EPSILON);
      assertEquals(0.0, expected.getRotation().minus(flipped.getRotation()).getDegrees(), EPSILON);
    }
  }

  @Test
  void theSeasonsFieldIsFlippedAboutItsCenter() {
    // the center of the field, which is the origin, stays put
    Translation2d flipped = FieldFlipping.flip(Translation2d.ZERO);
    assertEquals(0.0, flipped.getX(), EPSILON);
    assertEquals(0.0, flipped.getY(), EPSILON);

    // a tag on the blue alliance's end flips to the matching tag on the red alliance's end (2026's
    // tag 26 on the blue hub, and tag 10 on the red hub)
    Pose2d blueHubFace =
        FieldConstants.defaultAprilTagType.getLayout().getTagPose(26).get().toPose2d();
    Pose2d redHubFace =
        FieldConstants.defaultAprilTagType.getLayout().getTagPose(10).get().toPose2d();
    Pose2d flippedFace = FieldFlipping.flip(blueHubFace);
    assertEquals(redHubFace.getX(), flippedFace.getX(), 0.01);
    assertEquals(redHubFace.getY(), flippedFace.getY(), 0.01);
    assertEquals(0.0, redHubFace.getRotation().minus(flippedFace.getRotation()).getDegrees(), 0.01);
  }
}
