package first.robot.configs;

import first.lib.RobotConfig;
import first.lib.swerve_drivetrain.swerve.SwerveConstants;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;

/*
 * Refer to the README for how to represent your robot's configuration. For more information on
 * these methods, refer to the documentation in the RobotConfig class.
 *
 * The Northstar test platform is a Mac mini with cameras on a bench, without a robot, run with the
 * robot simulation. Its cameras mirror the practice bot's (NewPracticeRobotConfig), so Northstar's
 * practice configs can run on it; when the practice bot's cameras change, change these to match.
 */
public class NorthstarTestPlatformConfig extends RobotConfig {
  private static final String FL_CAMERA_SERIAL_NUMBER = "40708542";
  private static final String FR_CAMERA_SERIAL_NUMBER = "40777404";
  private static final String BL_CAMERA_SERIAL_NUMBER = "40708556";
  // BR has no camera, as on the practice bot

  private static final int MONO_EXPOSURE = 2200;
  private static final double MONO_GAIN = 17.5;
  private static final double MONO_DENOISE = 1.0;

  // The practice bot's size and speed limits. The test platform has no drivetrain, but the robot
  // code derives the drivetrain's and the drive-to-pose command's limits from these, and a motion
  // profile's limits must be positive.
  private static final double TRACKWIDTH_METERS = 0.57785; // 22.75 in
  private static final double WHEELBASE_METERS = 0.57785; // 22.75 in
  private static final double WHEEL_RADIUS_METERS = 0.0515507563;
  private static final Translation2d FRONT_RIGHT_CORNER_POSITION = new Translation2d(0.36, -0.36);
  private static final double ROBOT_WIDTH_WITH_BUMPERS_METERS = 0.88026; // 34.656 in
  private static final double ROBOT_LENGTH_WITH_BUMPERS_METERS = 0.88026; // 34.656 in
  private static final double MAX_VELOCITY_MPS = 5.117;
  private static final double DRIVE_TO_POSE_MAX_VELOCITY_MPS = 2.0;
  private static final double DRIVE_TO_POSE_MAX_ACCELERATION_MPSPS = 4.0;
  private static final double DRIVE_TO_POSE_DRIVE_TOLERANCE_METERS = 0.06;
  private static final double DRIVE_TO_POSE_THETA_TOLERANCE_RADIANS = 0.02;

  // the practice bot's transforms, for its diagonal camera mounts

  // Front left camera
  private static final Transform3d ROBOT_TO_FL_CAMERA =
      new Transform3d(
          new Translation3d(
              UnitConversions.inchesToMeters(8.0165),
              UnitConversions.inchesToMeters(11.4425),
              UnitConversions.inchesToMeters(7.436)),
          new Rotation3d(
              0, UnitConversions.degreesToRadians(-30), UnitConversions.degreesToRadians(52.239)));

  // Front right camera
  private static final Transform3d ROBOT_TO_FR_CAMERA =
      new Transform3d(
          new Translation3d(
              UnitConversions.inchesToMeters(8.0165),
              UnitConversions.inchesToMeters(-11.4425),
              UnitConversions.inchesToMeters(7.436)),
          new Rotation3d(
              0, UnitConversions.degreesToRadians(-30), UnitConversions.degreesToRadians(-52.239)));

  // Back left camera
  private static final Transform3d ROBOT_TO_BL_CAMERA =
      new Transform3d(
          new Translation3d(
              UnitConversions.inchesToMeters(-8.0165),
              UnitConversions.inchesToMeters(11.4425),
              UnitConversions.inchesToMeters(7.436)),
          new Rotation3d(
              0, UnitConversions.degreesToRadians(-30), UnitConversions.degreesToRadians(142.239)));

  @Override
  public CameraConfig[] getCameraConfigs() {
    return new CameraConfig[] {
      CameraConfig.builder()
          .robotToCameraTransform(ROBOT_TO_FL_CAMERA)
          .id(FL_CAMERA_SERIAL_NUMBER)
          .location("FL")
          .width(1920)
          .height(1200)
          .exposure(MONO_EXPOSURE)
          .gain(MONO_GAIN)
          .denoise(MONO_DENOISE)
          .stdDevFactor(1.0)
          .build(),
      CameraConfig.builder()
          .robotToCameraTransform(ROBOT_TO_FR_CAMERA)
          .id(FR_CAMERA_SERIAL_NUMBER)
          .location("FR")
          .width(1920)
          .height(1200)
          .exposure(MONO_EXPOSURE)
          .gain(MONO_GAIN)
          .denoise(MONO_DENOISE)
          .stdDevFactor(1.0)
          .build(),
      CameraConfig.builder()
          .robotToCameraTransform(ROBOT_TO_BL_CAMERA)
          .id(BL_CAMERA_SERIAL_NUMBER)
          .location("BL")
          .width(1920)
          .height(1200)
          .exposure(MONO_EXPOSURE)
          .gain(MONO_GAIN)
          .denoise(MONO_DENOISE)
          .stdDevFactor(1.0)
          .build(),
    };
  }

  @Override
  public boolean getPhoenix6Licensed() {
    return true;
  }

  @Override
  public double getOdometryUpdateFrequency() {
    return 250.0;
  }

  @Override
  public double getRobotMaxVelocityMPS() {
    return MAX_VELOCITY_MPS;
  }

  @Override
  public Translation2d getFrontRightCornerPosition() {
    return FRONT_RIGHT_CORNER_POSITION;
  }

  @Override
  public double getRobotWidthWithBumpersMeters() {
    return ROBOT_WIDTH_WITH_BUMPERS_METERS;
  }

  @Override
  public double getRobotLengthWithBumpersMeters() {
    return ROBOT_LENGTH_WITH_BUMPERS_METERS;
  }

  @Override
  public double getDriveToPoseDriveMaxVelocityMPS() {
    return DRIVE_TO_POSE_MAX_VELOCITY_MPS;
  }

  @Override
  public double getDriveToPoseDriveMaxAccelerationMPSPS() {
    return DRIVE_TO_POSE_MAX_ACCELERATION_MPSPS;
  }

  @Override
  public double getDriveToPoseDriveToleranceMeters() {
    return DRIVE_TO_POSE_DRIVE_TOLERANCE_METERS;
  }

  @Override
  public double getDriveToPoseThetaToleranceRad() {
    return DRIVE_TO_POSE_THETA_TOLERANCE_RADIANS;
  }

  @Override
  public SwerveConstants getSwerveConstants() {
    return SwerveConstants.MK5N_R2_CONSTANTS;
  }

  @Override
  public int[] getSwerveDriveMotorCANIDs() {
    return new int[] {};
  }

  @Override
  public int[] getSwerveSteerMotorCANIDs() {
    return new int[] {};
  }

  @Override
  public int[] getSwerveSteerEncoderCANIDs() {
    return new int[] {};
  }

  @Override
  public double[] getSwerveSteerOffsetsRots() {
    return new double[] {};
  }

  @Override
  public int getGyroCANID() {
    return 0;
  }

  @Override
  public double getTrackwidthMeters() {
    return TRACKWIDTH_METERS;
  }

  @Override
  public double getWheelbaseMeters() {
    return WHEELBASE_METERS;
  }

  @Override
  public double getWheelRadiusMeters() {
    return WHEEL_RADIUS_METERS;
  }
}
