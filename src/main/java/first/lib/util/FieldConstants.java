// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package first.lib.util;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Filesystem;
import org.wpilib.util.Alert;

@java.lang.SuppressWarnings({"java:S112", "java:S115", "java:S1118", "java:S3077"})

/**
 * Contains information for location of field element and other useful reference points.
 *
 * <p>NOTE: All constants are defined relative to WPILib's field coordinate system (2027 and later):
 * the origin is at the center of the field, the positive x axis points toward the blue alliance
 * wall, and the positive y axis is 90° counterclockwise from it. Constants named for the alliance
 * or the opposing alliance (e.g., "opp") are from the perspective of the blue alliance station; so,
 * a blue alliance driver's "forward" is the negative x direction, and their "left" is the negative
 * y direction. (Through 2026, the origin was the corner of the field to the right of the blue
 * alliance driver station, with the positive x axis pointing away from the blue alliance wall; each
 * of these constants is rotated 180° about the center of the field from 6328's 2026 value.)
 */
public class FieldConstants {
  public static final FieldType fieldType = FieldType.WELDED;

  // AprilTag related constants
  public static final int aprilTagCount = AprilTagLayoutType.OFFICIAL.getLayout().getTags().size();
  public static final double aprilTagWidth = UnitConversions.inchesToMeters(6.5);
  public static final AprilTagLayoutType defaultAprilTagType = AprilTagLayoutType.OFFICIAL;

  // Field dimensions
  public static final double fieldLength = AprilTagLayoutType.OFFICIAL.getLayout().getFieldLength();
  public static final double fieldWidth = AprilTagLayoutType.OFFICIAL.getLayout().getFieldWidth();
  // FIXME: set this season's symmetry, which is how poses are flipped from one alliance's end of
  // the field to the other's (refer to FieldFlipping). 2026's field was flipped rotationally.
  public static final FieldFlipping.Symmetry fieldSymmetry = FieldFlipping.Symmetry.ROTATIONAL;

  /**
   * Officially defined and relevant vertical lines found on the field (defined by X-axis offset)
   */
  public static class LinesVertical {
    public static final double center = 0.0;
    public static final double starting =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX();
    public static final double allianceZone = starting;
    public static final double hubCenter =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX() - Hub.width / 2.0;
    public static final double neutralZoneNear = center + UnitConversions.inchesToMeters(120);
    public static final double neutralZoneFar = center - UnitConversions.inchesToMeters(120);
    public static final double oppHubCenter =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(4).get().getX() - Hub.width / 2.0;
    public static final double oppAllianceZone =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(10).get().getX();
  }

  /**
   * Officially defined and relevant horizontal lines found on the field (defined by Y-axis offset)
   *
   * <p>NOTE: The field element start and end are always left to right from the perspective of the
   * alliance station
   */
  public static class LinesHorizontal {

    public static final double center = 0.0;

    // Right of hub
    public static final double rightBumpStart = Hub.nearRightCorner.getY();
    public static final double rightBumpEnd = rightBumpStart + RightBump.width;
    public static final double rightTrenchOpenStart =
        rightBumpEnd + UnitConversions.inchesToMeters(12.0);
    public static final double rightTrenchOpenEnd = fieldWidth / 2.0;

    // Left of hub
    public static final double leftBumpEnd = Hub.nearLeftCorner.getY();
    public static final double leftBumpStart = leftBumpEnd - LeftBump.width;
    public static final double leftTrenchOpenEnd =
        leftBumpStart - UnitConversions.inchesToMeters(12.0);
    public static final double leftTrenchOpenStart = -fieldWidth / 2.0;
  }

  /** Hub related constants */
  public static class Hub {

    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(47.0);
    public static final double height =
        UnitConversions.inchesToMeters(72.0); // includes the catcher at the top
    public static final double innerWidth = UnitConversions.inchesToMeters(41.7);
    public static final double innerHeight = UnitConversions.inchesToMeters(56.5);

    // Relevant reference points on alliance side
    public static final Translation3d topCenterPoint =
        new Translation3d(
            AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX() - width / 2.0,
            0.0,
            height);
    public static final Translation3d innerCenterPoint =
        new Translation3d(
            AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().getX() - width / 2.0,
            0.0,
            innerHeight);

    public static final Translation2d nearLeftCorner =
        new Translation2d(topCenterPoint.getX() + width / 2.0, -width / 2.0);
    public static final Translation2d nearRightCorner =
        new Translation2d(topCenterPoint.getX() + width / 2.0, width / 2.0);
    public static final Translation2d farLeftCorner =
        new Translation2d(topCenterPoint.getX() - width / 2.0, -width / 2.0);
    public static final Translation2d farRightCorner =
        new Translation2d(topCenterPoint.getX() - width / 2.0, width / 2.0);

    // Relevant reference points on the opposite side
    public static final Translation3d oppTopCenterPoint =
        new Translation3d(
            AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(4).get().getX() - width / 2.0,
            0.0,
            height);
    public static final Translation2d oppNearLeftCorner =
        new Translation2d(oppTopCenterPoint.getX() + width / 2.0, -width / 2.0);
    public static final Translation2d oppNearRightCorner =
        new Translation2d(oppTopCenterPoint.getX() + width / 2.0, width / 2.0);
    public static final Translation2d oppFarLeftCorner =
        new Translation2d(oppTopCenterPoint.getX() - width / 2.0, -width / 2.0);
    public static final Translation2d oppFarRightCorner =
        new Translation2d(oppTopCenterPoint.getX() - width / 2.0, width / 2.0);

    // Hub faces
    public static final Pose2d nearFace =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(26).get().toPose2d();
    public static final Pose2d farFace =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(20).get().toPose2d();
    public static final Pose2d rightFace =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(18).get().toPose2d();
    public static final Pose2d leftFace =
        AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(21).get().toPose2d();
  }

  /** Left Bump related constants */
  public static class LeftBump {

    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(73.0);
    public static final double height = UnitConversions.inchesToMeters(6.513);
    public static final double depth = UnitConversions.inchesToMeters(44.4);

    // Relevant reference points on alliance side
    public static final Translation2d nearLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter + width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d nearRightCorner = Hub.nearLeftCorner;
    public static final Translation2d farLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter - width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d farRightCorner = Hub.farLeftCorner;

    // Relevant reference points on opposing side
    public static final Translation2d oppNearLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter + width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d oppNearRightCorner = Hub.oppNearLeftCorner;
    public static final Translation2d oppFarLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter - width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d oppFarRightCorner = Hub.oppFarLeftCorner;
  }

  /** Right Bump related constants */
  public static class RightBump {
    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(73.0);
    public static final double height = UnitConversions.inchesToMeters(6.513);
    public static final double depth = UnitConversions.inchesToMeters(44.4);

    // Relevant reference points on alliance side
    public static final Translation2d nearLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter - width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d nearRightCorner = Hub.nearLeftCorner;
    public static final Translation2d farLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter + width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d farRightCorner = Hub.farLeftCorner;

    // Relevant reference points on opposing side
    public static final Translation2d oppNearLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter - width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d oppNearRightCorner = Hub.oppNearLeftCorner;
    public static final Translation2d oppFarLeftCorner =
        new Translation2d(
            LinesVertical.hubCenter + width / 2,
            fieldWidth / 2 - UnitConversions.inchesToMeters(255));
    public static final Translation2d oppFarRightCorner = Hub.oppFarLeftCorner;
  }

  /** Left Trench related constants */
  public static class LeftTrench {
    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(65.65);
    public static final double depth = UnitConversions.inchesToMeters(47.0);
    public static final double height = UnitConversions.inchesToMeters(40.25);
    public static final double openingWidth = UnitConversions.inchesToMeters(50.34);
    public static final double openingHeight = UnitConversions.inchesToMeters(22.25);

    // Relevant reference points on alliance side
    public static final Translation3d openingTopLeft =
        new Translation3d(LinesVertical.hubCenter, -fieldWidth / 2, openingHeight);
    public static final Translation3d openingTopRight =
        new Translation3d(LinesVertical.hubCenter, -fieldWidth / 2 + openingWidth, openingHeight);

    // Relevant reference points on opposing side
    public static final Translation3d oppOpeningTopLeft =
        new Translation3d(LinesVertical.oppHubCenter, -fieldWidth / 2, openingHeight);
    public static final Translation3d oppOpeningTopRight =
        new Translation3d(
            LinesVertical.oppHubCenter, -fieldWidth / 2 + openingWidth, openingHeight);
  }

  public static class RightTrench {

    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(65.65);
    public static final double depth = UnitConversions.inchesToMeters(47.0);
    public static final double height = UnitConversions.inchesToMeters(40.25);
    public static final double openingWidth = UnitConversions.inchesToMeters(50.34);
    public static final double openingHeight = UnitConversions.inchesToMeters(22.25);

    // Relevant reference points on alliance side
    public static final Translation3d openingTopLeft =
        new Translation3d(LinesVertical.hubCenter, fieldWidth / 2 - openingWidth, openingHeight);
    public static final Translation3d openingTopRight =
        new Translation3d(LinesVertical.hubCenter, fieldWidth / 2, openingHeight);

    // Relevant reference points on opposing side
    public static final Translation3d oppOpeningTopLeft =
        new Translation3d(LinesVertical.oppHubCenter, fieldWidth / 2 - openingWidth, openingHeight);
    public static final Translation3d oppOpeningTopRight =
        new Translation3d(LinesVertical.oppHubCenter, fieldWidth / 2, openingHeight);
  }

  /** Tower related constants */
  public static class Tower {
    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(49.25);
    public static final double depth = UnitConversions.inchesToMeters(45.0);
    public static final double height = UnitConversions.inchesToMeters(78.25);
    public static final double innerOpeningWidth = UnitConversions.inchesToMeters(32.250);
    // the x coordinate of the front face of the alliance's tower, which is 43.51" from the wall
    public static final double frontFaceX = fieldLength / 2 - UnitConversions.inchesToMeters(43.51);

    public static final double uprightHeight = UnitConversions.inchesToMeters(72.1);

    // Rung heights from the floor
    public static final double lowRungHeight = UnitConversions.inchesToMeters(27.0);
    public static final double midRungHeight = UnitConversions.inchesToMeters(45.0);
    public static final double highRungHeight = UnitConversions.inchesToMeters(63.0);

    // Relevant reference points on alliance side
    public static final Translation2d centerPoint =
        new Translation2d(
            frontFaceX, AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(31).get().getY());
    public static final Translation2d leftUpright =
        new Translation2d(
            frontFaceX,
            (AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(31).get().getY())
                - innerOpeningWidth / 2
                - UnitConversions.inchesToMeters(0.75));
    public static final Translation2d rightUpright =
        new Translation2d(
            frontFaceX,
            (AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(31).get().getY())
                + innerOpeningWidth / 2
                + UnitConversions.inchesToMeters(0.75));

    // Relevant reference points on opposing side
    public static final Translation2d oppCenterPoint =
        new Translation2d(
            -frontFaceX, AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(15).get().getY());
    public static final Translation2d oppLeftUpright =
        new Translation2d(
            -frontFaceX,
            (AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(15).get().getY())
                - innerOpeningWidth / 2
                - UnitConversions.inchesToMeters(0.75));
    public static final Translation2d oppRightUpright =
        new Translation2d(
            -frontFaceX,
            (AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(15).get().getY())
                + innerOpeningWidth / 2
                + UnitConversions.inchesToMeters(0.75));
  }

  public static class Depot {
    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(42.0);
    public static final double depth = UnitConversions.inchesToMeters(27.0);
    public static final double height = UnitConversions.inchesToMeters(1.125);
    public static final double distanceFromCenterY = UnitConversions.inchesToMeters(75.93);

    // Relevant reference points on alliance side
    public static final Translation3d depotCenter =
        new Translation3d(fieldLength / 2 - depth, -distanceFromCenterY, height);
    public static final Translation3d leftCorner =
        new Translation3d(fieldLength / 2 - depth, -distanceFromCenterY - (width / 2), height);
    public static final Translation3d rightCorner =
        new Translation3d(fieldLength / 2 - depth, -distanceFromCenterY + (width / 2), height);
  }

  public static class Outpost {
    // Dimensions
    public static final double width = UnitConversions.inchesToMeters(31.8);
    public static final double openingDistanceFromFloor = UnitConversions.inchesToMeters(28.1);
    public static final double height = UnitConversions.inchesToMeters(7.0);

    // Relevant reference points on alliance side
    public static final Translation2d centerPoint =
        new Translation2d(
            fieldLength / 2, AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(29).get().getY());
  }

  public enum FieldType {
    ANDYMARK("andymark"),
    WELDED("welded");

    private final String jsonFolder;

    // written out rather than generated by Lombok; refer to
    // RobotConfig.CameraConfig.CameraConfigBuilder
    FieldType(String jsonFolder) {
      this.jsonFolder = jsonFolder;
    }

    public String getJsonFolder() {
      return jsonFolder;
    }
  }

  public enum AprilTagLayoutType {
    OFFICIAL("2026-official"),
    NONE("2026-none");

    private final String name;
    private volatile Field layout;
    private volatile String layoutString;
    private Alert noAprilTagLayoutAlert;
    private Alert unofficialAprilTagLayoutAlert;

    AprilTagLayoutType(String name) {
      this.name = name;
      this.noAprilTagLayoutAlert =
          new Alert(
              name + "FieldFileNotFound",
              "No AprilTag layout file found. Update APRILTAG_FIELD_LAYOUT_PATH in VisionConstants.java",
              Alert.Level.MEDIUM);
      this.unofficialAprilTagLayoutAlert = new Alert(name + "UnofficialField", "", Alert.Level.LOW);
    }

    public Field getLayout() {
      if (layout == null) {
        synchronized (this) {
          if (layout == null) {
            try {
              Path p =
                  Path.of(
                      Filesystem.getDeployDirectory().getPath(),
                      "apriltags",
                      fieldType.getJsonFolder(),
                      name + ".json");
              layout = Field.loadFromFile(p);
              layoutString = Files.readString(p);
              noAprilTagLayoutAlert.set(false);

              // AprilTag layout alert
              if (this != OFFICIAL) {
                unofficialAprilTagLayoutAlert.set(true);
                unofficialAprilTagLayoutAlert.setText(
                    "Unofficial AprilTag layout in use (" + this.name + ").");
              }
            } catch (IOException e) {
              noAprilTagLayoutAlert.set(true);
              throw new RuntimeException(e);
            }
          }
        }
      }
      return layout;
    }

    public String getLayoutString() {
      if (layoutString == null) {
        getLayout();
      }
      return layoutString;
    }
  }
}
