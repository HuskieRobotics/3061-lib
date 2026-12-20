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

  @BeforeEach
  void createZones() {
    zones = new FieldZones(iteration::get, alliance::get);
    zones.setPoseSupplier(pose::get);
    // the blue alliance's end of the field, and a smaller zone within it
    zones.addZone("AllianceZone", rectangle(0.0, 0.0, 4.0, FieldConstants.fieldWidth));
    zones.addZone("Corner", rectangle(0.0, 0.0, 1.0, 1.0));
    // two regions at the blue end of the field, and their flipped copies at the red end
    zones.addZoneAtBothEnds("Trench", rectangle(5.0, 0.0, 6.0, 1.0), rectangle(5.0, 7.0, 6.0, 8.0));
  }

  @Test
  void blueRobotNearBlueWallIsInItsAllianceZone() {
    nextIterationAt(at(2.0, 4.0));
    assertTrue(zones.isInZone("AllianceZone"));
    assertEquals("AllianceZone", zones.getZone());
  }

  @Test
  void redRobotNearRedWallIsInItsAllianceZone() {
    alliance.set(Alliance.RED);
    nextIterationAt(FieldFlipping.flip(at(2.0, 4.0)));
    assertTrue(zones.isInZone("AllianceZone"));
  }

  @Test
  void redRobotNearBlueWallIsNotInItsAllianceZone() {
    alliance.set(Alliance.RED);
    nextIterationAt(at(2.0, 4.0));
    assertFalse(zones.isInZone("AllianceZone"));
    assertEquals(FieldZones.NONE, zones.getZone());
  }

  @Test
  void zoneAtBothEndsContainsEachOfItsRegionsAtEitherEndForEitherAlliance() {
    Pose2d[] inTrench = {
      at(5.5, 0.5), at(5.5, 7.5), FieldFlipping.flip(at(5.5, 0.5)), FieldFlipping.flip(at(5.5, 7.5))
    };
    for (Alliance robotAlliance : Alliance.values()) {
      alliance.set(robotAlliance);
      for (Pose2d robotPose : inTrench) {
        nextIterationAt(robotPose);
        assertTrue(zones.isInZone("Trench"), robotAlliance + " robot at " + robotPose);
      }
      nextIterationAt(at(5.5, 4.0));
      assertFalse(zones.isInZone("Trench"));
    }
  }

  @Test
  void firstZoneAddedIsTheZoneWhereZonesOverlap() {
    nextIterationAt(at(0.5, 0.5));
    assertTrue(zones.isInZone("AllianceZone"));
    assertTrue(zones.isInZone("Corner"));
    assertEquals("AllianceZone", zones.getZone());
  }

  @Test
  void robotOutsideEveryZoneIsInNone() {
    nextIterationAt(at(8.0, 4.0));
    assertEquals(FieldZones.NONE, zones.getZone());
  }

  @Test
  void answersHoldForTheWholeIteration() {
    nextIterationAt(at(2.0, 4.0));
    assertTrue(zones.isInZone("AllianceZone"));
    // the pose changes partway through the iteration (e.g., a vision update)
    pose.set(at(8.0, 4.0));
    assertTrue(zones.isInZone("AllianceZone"));
    iteration.incrementAndGet();
    assertFalse(zones.isInZone("AllianceZone"));
  }

  @Test
  void robotIsInNoZoneWithoutAPose() {
    FieldZones withoutPose = new FieldZones(iteration::get, alliance::get);
    withoutPose.addZone("AllianceZone", rectangle(0.0, 0.0, 4.0, FieldConstants.fieldWidth));
    assertFalse(withoutPose.isInZone("AllianceZone"));
    assertEquals(FieldZones.NONE, withoutPose.getZone());
  }

  @Test
  void zoneAddedPartwayThroughAnIterationIsAnswered() {
    nextIterationAt(at(0.5, 0.5));
    assertEquals("AllianceZone", zones.getZone());
    zones.addZone("Start", rectangle(0.0, 0.0, 2.0, 2.0));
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
