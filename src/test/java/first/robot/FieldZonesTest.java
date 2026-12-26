package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.lib.util.FieldConstants;
import first.lib.util.FieldFlipping;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

class FieldZonesTest {
  private final AtomicLong iteration = new AtomicLong(0);
  private final AtomicReference<Alliance> alliance = new AtomicReference<>(Alliance.BLUE);
  private final AtomicReference<Pose2d> pose = new AtomicReference<>(new Pose2d());
  private FieldZones zones;

  private static Region2d rectangle(double minX, double minY, double maxX, double maxY) {
    return new Region2d(
        new Translation2d[] {
          new Translation2d(minX, minY),
          new Translation2d(maxX, minY),
          new Translation2d(maxX, maxY),
          new Translation2d(minX, maxY)
        });
  }

  private static Pose2d at(double x, double y) {
    return new Pose2d(x, y, new Rotation2d());
  }

  /** Moves the robot to the specified position at the start of the next iteration. */
  private void nextIterationAt(Pose2d robotPose) {
    pose.set(robotPose);
    iteration.incrementAndGet();
  }

  // the origin of the field is its center (from 2027), and the positive x axis points toward the
  // blue alliance wall; so, the blue alliance wall is at x = fieldLength / 2, and the side walls
  // are
  // at y = ±fieldWidth / 2
  private static final double BLUE_WALL = FieldConstants.fieldLength / 2.0;
  private static final double SIDE_WALL = FieldConstants.fieldWidth / 2.0;

  /** The 4 m of the field nearest the blue alliance wall. */
  private static Region2d blueAllianceZone() {
    return rectangle(BLUE_WALL - 4.0, -SIDE_WALL, BLUE_WALL, SIDE_WALL);
  }

  @BeforeEach
  void createZones() {
    zones = new FieldZones(iteration::get, alliance::get);
    zones.setPoseSupplier(pose::get);
    // the blue alliance's end of the field, and a smaller zone within it
    zones.addZone("AllianceZone", blueAllianceZone());
    zones.addZone("Corner", rectangle(BLUE_WALL - 1.0, SIDE_WALL - 1.0, BLUE_WALL, SIDE_WALL));
    // two regions at the blue end of the field, and their flipped copies at the red end
    zones.addZoneAtBothEnds(
        "Trench",
        rectangle(BLUE_WALL - 6.0, SIDE_WALL - 1.0, BLUE_WALL - 5.0, SIDE_WALL),
        rectangle(BLUE_WALL - 6.0, -SIDE_WALL, BLUE_WALL - 5.0, -SIDE_WALL + 1.0));
  }

  @Test
  void blueRobotNearBlueWallIsInItsAllianceZone() {
    nextIterationAt(at(BLUE_WALL - 2.0, 0.0));
    assertTrue(zones.isInZone("AllianceZone"));
    assertEquals("AllianceZone", zones.getZone());
  }

  @Test
  void redRobotNearRedWallIsInItsAllianceZone() {
    alliance.set(Alliance.RED);
    nextIterationAt(FieldFlipping.flip(at(BLUE_WALL - 2.0, 0.0)));
    assertTrue(zones.isInZone("AllianceZone"));
  }

  @Test
  void redRobotNearBlueWallIsNotInItsAllianceZone() {
    alliance.set(Alliance.RED);
    nextIterationAt(at(BLUE_WALL - 2.0, 0.0));
    assertFalse(zones.isInZone("AllianceZone"));
    assertEquals(FieldZones.NONE, zones.getZone());
  }

  @Test
  void zoneAtBothEndsContainsEachOfItsRegionsAtEitherEndForEitherAlliance() {
    Pose2d nearOneSideWall = at(BLUE_WALL - 5.5, SIDE_WALL - 0.5);
    Pose2d nearTheOtherSideWall = at(BLUE_WALL - 5.5, -SIDE_WALL + 0.5);
    Pose2d[] inTrench = {
      nearOneSideWall,
      nearTheOtherSideWall,
      FieldFlipping.flip(nearOneSideWall),
      FieldFlipping.flip(nearTheOtherSideWall)
    };
    for (Alliance robotAlliance : Alliance.values()) {
      alliance.set(robotAlliance);
      for (Pose2d robotPose : inTrench) {
        nextIterationAt(robotPose);
        assertTrue(zones.isInZone("Trench"), robotAlliance + " robot at " + robotPose);
      }
      nextIterationAt(at(BLUE_WALL - 5.5, 0.0));
      assertFalse(zones.isInZone("Trench"));
    }
  }

  @Test
  void firstZoneAddedIsTheZoneWhereZonesOverlap() {
    nextIterationAt(at(BLUE_WALL - 0.5, SIDE_WALL - 0.5));
    assertTrue(zones.isInZone("AllianceZone"));
    assertTrue(zones.isInZone("Corner"));
    assertEquals("AllianceZone", zones.getZone());
  }

  @Test
  void robotOutsideEveryZoneIsInNone() {
    // the center of the field
    nextIterationAt(at(0.0, 0.0));
    assertEquals(FieldZones.NONE, zones.getZone());
  }

  @Test
  void answersHoldForTheWholeIteration() {
    nextIterationAt(at(BLUE_WALL - 2.0, 0.0));
    assertTrue(zones.isInZone("AllianceZone"));
    // the pose changes partway through the iteration (e.g., a vision update)
    pose.set(at(0.0, 0.0));
    assertTrue(zones.isInZone("AllianceZone"));
    iteration.incrementAndGet();
    assertFalse(zones.isInZone("AllianceZone"));
  }

  @Test
  void robotIsInNoZoneWithoutAPose() {
    FieldZones withoutPose = new FieldZones(iteration::get, alliance::get);
    withoutPose.addZone("AllianceZone", blueAllianceZone());
    assertFalse(withoutPose.isInZone("AllianceZone"));
    assertEquals(FieldZones.NONE, withoutPose.getZone());
  }

  @Test
  void zoneAddedPartwayThroughAnIterationIsAnswered() {
    nextIterationAt(at(BLUE_WALL - 0.5, SIDE_WALL - 0.5));
    assertEquals("AllianceZone", zones.getZone());
    zones.addZone("Start", rectangle(BLUE_WALL - 2.0, SIDE_WALL - 2.0, BLUE_WALL, SIDE_WALL));
    assertTrue(zones.isInZone("Start"));
  }

  @Test
  void askingAboutAnUnknownZoneFails() {
    assertThrows(IllegalArgumentException.class, () -> zones.isInZone("NeutralZone"));
  }

  @Test
  void invalidZonesAreRejected() {
    Region2d region = rectangle(0, 0, 1, 1);
    assertThrows(IllegalArgumentException.class, () -> zones.addZone("Alliance/Zone", region));
    assertThrows(IllegalArgumentException.class, () -> zones.addZone("Corner", region));
    assertThrows(IllegalArgumentException.class, () -> zones.addZoneAtBothEnds("Bump"));
  }
}
