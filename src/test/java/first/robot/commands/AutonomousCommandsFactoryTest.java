package first.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import bline.path.Path;
import first.lib.util.FieldFlipping;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;

class AutonomousCommandsFactoryTest {

  private static final double TOLERANCE = 1e-9;
  // BLine's path files store headings in radians to 6 decimal places (e.g., 3.141593 for 180°)
  private static final double PATH_FILE_HEADING_TOLERANCE = 1e-6;

  @BeforeAll
  static void setUp() {
    // as RobotContainer does, so that BLine flips paths in WPILib 2027's field coordinate system
    FieldFlipping.configurePathLibraries();
  }

  private static void assertPoseEquals(Pose2d expected, Pose2d actual) {
    assertPoseEquals(expected, actual, TOLERANCE);
  }

  private static void assertPoseEquals(Pose2d expected, Pose2d actual, double headingTolerance) {
    assertEquals(expected.getX(), actual.getX(), TOLERANCE, "x");
    assertEquals(expected.getY(), actual.getY(), TOLERANCE, "y");
    assertEquals(
        0.0,
        actual.getRotation().minus(expected.getRotation()).getRadians(),
        headingTolerance,
        "heading");
  }

  @Test
  void onTheRedAllianceATuningPathStartsAtItsFlippedStart() {
    Path path = new Path("rotationTuning");
    Pose2d authoredStart = path.getStartPose();

    assertPoseEquals(
        FieldFlipping.flip(authoredStart),
        AutonomousCommandsFactory.asFollowed(path, true).getStartPose());
  }

  @Test
  void onTheBlueAllianceATuningPathStartsAtItsAuthoredStart() {
    Path path = new Path("rotationTuning");

    assertPoseEquals(
        path.getStartPose(), AutonomousCommandsFactory.asFollowed(path, false).getStartPose());
  }

  @Test
  void onTheRedAllianceTheStartPointIsFlipped() {
    assertPoseEquals(
        AutonomousCommandsFactory.START_POINT, AutonomousCommandsFactory.getStartPoint(false));
    assertPoseEquals(
        FieldFlipping.flip(AutonomousCommandsFactory.START_POINT),
        AutonomousCommandsFactory.getStartPoint(true));
  }

  @Test
  void onEachAllianceATuningPathStartsAtTheStartPoint() {
    Path path = new Path("rotationTuning");

    for (boolean flip : new boolean[] {false, true}) {
      assertPoseEquals(
          AutonomousCommandsFactory.getStartPoint(flip),
          AutonomousCommandsFactory.asFollowed(path, flip).getStartPose(),
          PATH_FILE_HEADING_TOLERANCE);
    }
  }

  @Test
  void flippingForTheRedAllianceDoesntChangeTheAuthoredPath() {
    Path path = new Path("rotationTuning");
    Pose2d authoredStart = path.getStartPose();

    AutonomousCommandsFactory.asFollowed(path, true);

    assertFalse(path.isFlipped());
    assertPoseEquals(authoredStart, path.getStartPose());
  }
}
