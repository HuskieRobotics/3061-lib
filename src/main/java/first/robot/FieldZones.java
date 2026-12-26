package first.robot;

import first.lib.util.FieldFlipping;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.LongSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;

/**
 * This singleton class models the field's named zones: it answers whether the robot is in a zone,
 * for commands and subsystems that behave differently in different parts of the field, and logs
 * which zones the robot is in, so that questions about where the robot was during a match can be
 * answered from the log (e.g., how long it spent in each zone, how many times it entered a zone,
 * and where it was when autonomous ended).
 *
 * <p>Each season defines its zones from the game manual (refer to RobotContainer's constructField
 * method). Like auto paths, zones are always defined for a blue-alliance robot. There are two
 * kinds:
 *
 * <ul>
 *   <li>A zone added with {@link #addZone} belongs to an alliance. For a red-alliance robot, the
 *       robot's pose is flipped before it is compared to the zone. So, a zone named "AllianceZone"
 *       is always the robot's own alliance zone, whichever its alliance.
 *   <li>A zone added with {@link #addZoneAtBothEnds} is at both ends of the field, such as the
 *       trenches or bumps that both alliances have. It is defined at the blue end, and its flipped
 *       copy at the red end is part of the zone, whichever the robot's alliance.
 * </ul>
 *
 * <p>A zone may be made of several regions (e.g., the left and right trenches), and zones may
 * overlap. Zone names become parts of log entries' names, so they should be fixed for the season.
 *
 * <p>The zones are evaluated once per iteration: the first time any zone is asked about, or in
 * {@link #update} if none is. So, every question asked in an iteration gets the same answer, and
 * the log records exactly the answers that the robot acted on. Ask about zones only after the
 * drivetrain and vision have updated the robot's pose: from commands, or from subsystems created
 * after the drivetrain and vision (subsystems' periodic methods are invoked in the order that the
 * subsystems were created). A subsystem whose periodic method is invoked earlier would get answers
 * for the previous iteration's pose.
 *
 * <p>The following are logged once a zone has been added and the pose supplier has been set:
 *
 * <ul>
 *   <li>Field/InZone/[name]: true while the robot is in the zone
 *   <li>Field/Zone: the name of the first zone, in the order that they were added, that the robot
 *       is in; NONE if it isn't in any. Add the zones that divide the field without overlapping
 *       (e.g., the alliance, neutral, and opponent alliance zones) first, so that this says where
 *       on the field the robot is.
 *   <li>Field/ZoneOutlines/[name]/[index]: the outline of each of the zone's regions, as poses that
 *       AdvantageScope draws as a closed line, where they are for the robot's alliance. These are
 *       logged again whenever the robot's alliance changes.
 * </ul>
 */
public class FieldZones {
  public static final String NONE = "None";

  private static final String ZONE_KEY = "Field/Zone";
  private static final String IN_ZONE_KEY_PREFIX = "Field/InZone/";
  private static final String OUTLINE_KEY_PREFIX = "Field/ZoneOutlines/";

  private static FieldZones instance = null;

  private record Zone(String name, Region2d[] regions, boolean atBothEnds, String key) {}

  private final List<Zone> zones = new ArrayList<>();
  private final Map<String, Integer> zoneIndices = new HashMap<>();

  // the timestamp of the current iteration, which is the same for every call in an iteration
  private final LongSupplier iterationTimestamp;
  private final Supplier<Alliance> alliance;
  private Supplier<Pose2d> robotPose = null;

  // the zones the robot is in, evaluated once per iteration; refer to evaluate
  private long evaluatedTimestamp = Long.MIN_VALUE;
  private boolean[] inZone = new boolean[0];
  private String currentZone = NONE;

  // the alliance for which the zones' outlines were last logged; null if they need to be logged
  private Alliance outlinesAlliance = null;

  /**
   * Get the singleton instance of the FieldZones class.
   *
   * @return the singleton instance of the FieldZones class
   */
  public static FieldZones getInstance() {
    if (instance == null) {
      instance =
          new FieldZones(Logger::getTimestampNanos, () -> Field2d.getInstance().getAlliance());
    }
    return instance;
  }

  /**
   * Creates a FieldZones object. Only tests should create one; everything else should use the
   * singleton instance.
   *
   * @param iterationTimestamp supplies a timestamp that is the same throughout an iteration and
   *     different from one iteration to the next
   * @param alliance supplies the robot's alliance
   */
  FieldZones(LongSupplier iterationTimestamp, Supplier<Alliance> alliance) {
    this.iterationTimestamp = iterationTimestamp;
    this.alliance = alliance;
  }

  /**
   * Sets where the robot's pose comes from. Until this is set, the robot isn't in any zone and
   * nothing is logged.
   *
   * @param robotPose supplies the pose of the robot in WPILib's field coordinate system (from 2027,
   *     the origin is the center of the field, and the positive x axis points toward the blue
   *     alliance wall)
   */
  public void setPoseSupplier(Supplier<Pose2d> robotPose) {
    this.robotPose = robotPose;
    this.evaluatedTimestamp = Long.MIN_VALUE;
  }

  /**
   * Adds a zone that belongs to an alliance (e.g., an alliance zone), defined for a blue-alliance
   * robot. For a red-alliance robot, it is where a blue-alliance robot's zone would be after
   * flipping the field.
   *
   * @param name the name of the zone (e.g., "AllianceZone"), which can't contain a slash
   * @param regions the regions that make up the zone, in the field's coordinates for a
   *     blue-alliance robot
   */
  public void addZone(String name, Region2d... regions) {
    this.add(name, regions, false);
  }

  /**
   * Adds a zone that is at both ends of the field (e.g., the trenches that both alliances have),
   * whichever the robot's alliance. Every region given is at the blue alliance's end, and each one
   * is also flipped to the red alliance's end, so the zone is made of twice as many regions as are
   * given. For example, the two trenches at the blue alliance's end, given as two regions, make one
   * zone that covers all four trenches.
   *
   * @param name the name of the zone (e.g., "Trench"), which can't contain a slash
   * @param regions the regions that make up the zone at the blue alliance's end of the field; each
   *     is also flipped to the red alliance's end
   */
  public void addZoneAtBothEnds(String name, Region2d... regions) {
    this.add(name, regions, true);
  }

  private void add(String name, Region2d[] regions, boolean atBothEnds) {
    if (name.contains("/")) {
      throw new IllegalArgumentException("a zone's name can't contain a slash: " + name);
    }
    if (this.zoneIndices.containsKey(name)) {
      throw new IllegalArgumentException("there is already a zone named " + name);
    }
    if (regions.length == 0) {
      throw new IllegalArgumentException("the zone " + name + " needs at least one region");
    }
    this.zoneIndices.put(name, this.zones.size());
    this.zones.add(new Zone(name, regions.clone(), atBothEnds, IN_ZONE_KEY_PREFIX + name));
    // the array changes size only when zones are added or cleared; evaluate() reuses it
    this.inZone = new boolean[this.zones.size()];
    this.evaluatedTimestamp = Long.MIN_VALUE;
    this.outlinesAlliance = null;
  }

  /** Removes all of the zones. */
  public void clearZones() {
    this.zones.clear();
    this.zoneIndices.clear();
    this.inZone = new boolean[0];
    this.evaluatedTimestamp = Long.MIN_VALUE;
    this.outlinesAlliance = null;
  }

  /**
   * Returns true if the robot is in the specified zone in this iteration.
   *
   * @param name the name of the zone
   * @return true if the robot is in the zone
   * @throws IllegalArgumentException if there is no zone with the specified name
   */
  public boolean isInZone(String name) {
    Integer index = this.zoneIndices.get(name);
    if (index == null) {
      throw new IllegalArgumentException("there is no zone named " + name);
    }
    this.evaluate();
    return this.inZone[index];
  }

  /**
   * Returns the name of the first zone, in the order that they were added, that the robot is in
   * this iteration.
   *
   * @return the name of the first zone that the robot is in; NONE if it isn't in any
   */
  public String getZone() {
    this.evaluate();
    return this.currentZone;
  }

  /**
   * Logs which zones the robot is in and, when the robot's alliance has changed, the zones'
   * outlines. This method should be invoked once per iteration, after everything that asks about
   * zones (e.g., from RobotContainer's periodic method).
   */
  public void update() {
    if (this.zones.isEmpty() || this.robotPose == null) {
      return;
    }

    this.evaluate();
    for (int i = 0; i < this.zones.size(); i++) {
      Logger.recordOutput(this.zones.get(i).key(), this.inZone[i]);
    }
    Logger.recordOutput(ZONE_KEY, this.currentZone);

    Alliance currentAlliance = this.alliance.get();
    if (currentAlliance != this.outlinesAlliance) {
      this.logOutlines(currentAlliance);
      this.outlinesAlliance = currentAlliance;
    }
  }

  /** Determines which zones the robot is in, unless that has been done in this iteration. */
  private void evaluate() {
    long timestamp = this.iterationTimestamp.getAsLong();
    if (timestamp == this.evaluatedTimestamp) {
      return;
    }
    this.evaluatedTimestamp = timestamp;
    this.currentZone = NONE;
    if (this.robotPose == null) {
      Arrays.fill(this.inZone, false);
      return;
    }

    // A zone that belongs to an alliance is compared to the pose as a blue-alliance robot would
    // see it. A zone at both ends of the field contains the pose if either the zone or its flipped
    // copy does, and the zone's flipped copy contains the pose if the zone contains the flipped
    // pose.
    Pose2d pose = this.robotPose.get();
    Pose2d flippedPose = FieldFlipping.flip(pose);
    Pose2d blueAlliancePose = this.alliance.get() == Alliance.RED ? flippedPose : pose;
    for (int i = 0; i < this.zones.size(); i++) {
      Zone zone = this.zones.get(i);
      this.inZone[i] =
          zone.atBothEnds()
              ? contains(zone.regions(), pose) || contains(zone.regions(), flippedPose)
              : contains(zone.regions(), blueAlliancePose);
      if (this.inZone[i] && this.currentZone.equals(NONE)) {
        this.currentZone = zone.name();
      }
    }
  }

  private static boolean contains(Region2d[] regions, Pose2d pose) {
    for (Region2d region : regions) {
      if (region.contains(pose)) {
        return true;
      }
    }
    return false;
  }

  private void logOutlines(Alliance currentAlliance) {
    for (Zone zone : this.zones) {
      List<Pose2d[]> outlines = new ArrayList<>();
      for (Region2d region : zone.regions()) {
        Pose2d[] outline = region.getOutline();
        if (zone.atBothEnds()) {
          outlines.add(outline);
          outlines.add(flip(outline));
        } else {
          outlines.add(currentAlliance == Alliance.RED ? flip(outline) : outline);
        }
      }
      for (int i = 0; i < outlines.size(); i++) {
        Logger.recordOutput(OUTLINE_KEY_PREFIX + zone.name() + "/" + i, outlines.get(i));
      }
    }
  }

  private static Pose2d[] flip(Pose2d[] poses) {
    return Arrays.stream(poses).map(FieldFlipping::flip).toArray(Pose2d[]::new);
  }
}
