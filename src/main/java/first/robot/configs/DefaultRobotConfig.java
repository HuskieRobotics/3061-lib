package first.robot.configs;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import first.lib.RobotConfig;
import first.lib.swerve_drivetrain.swerve.SwerveConstants;
import first.lib.util.FieldConstants;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;

/*
 * Refer to the README for how to represent your robot's configuration. For more information on
 * these methods, refer to the documentation in the RobotConfig class.
 */
public class DefaultRobotConfig extends RobotConfig {

  // FIXME: update all CAN IDs and steer offsets
  private static final int FRONT_LEFT_MODULE_DRIVE_MOTOR = 13;
  private static final int FRONT_LEFT_MODULE_STEER_MOTOR = 12;
  private static final int FRONT_LEFT_MODULE_STEER_ENCODER = 14;
  private static final double FRONT_LEFT_MODULE_STEER_OFFSET_ROTS = -0.22591;

  private static final int FRONT_RIGHT_MODULE_DRIVE_MOTOR = 16;
  private static final int FRONT_RIGHT_MODULE_STEER_MOTOR = 15;
  private static final int FRONT_RIGHT_MODULE_STEER_ENCODER = 17;
  private static final double FRONT_RIGHT_MODULE_STEER_OFFSET_ROTS = -0.390381;

  private static final int BACK_LEFT_MODULE_DRIVE_MOTOR = 7;
  private static final int BACK_LEFT_MODULE_STEER_MOTOR = 6;
  private static final int BACK_LEFT_MODULE_STEER_ENCODER = 8;
  private static final double BACK_LEFT_MODULE_STEER_OFFSET_ROTS = 0.327393;

  private static final int BACK_RIGHT_MODULE_DRIVE_MOTOR = 10;
  private static final int BACK_RIGHT_MODULE_STEER_MOTOR = 9;
  private static final int BACK_RIGHT_MODULE_STEER_ENCODER = 11;
  private static final double BACK_RIGHT_MODULE_STEER_OFFSET_ROTS = -0.336670;

  private static final int GYRO_ID = 3;

  // FIXME: update robot dimensions
  private static final double MASS_KG =
      62; // FIXME: update based on measured mass of robot with battery and bumpers
  private static final double MOI = 6.0; // FIXME: measure
  private static final double TRACKWIDTH_METERS = 0.523875;
  private static final double WHEELBASE_METERS = 0.52705;
  // the nominal radius of MK5n's 4-inch wheels; FIXME: run the wheel radius characterization
  private static final double WHEEL_RADIUS_METERS = 0.0508;
  // MK5n's tread; FIXME: update for the robot's wheels
  private static final double WHEEL_COEFFICIENT_OF_FRICTION = 1.5;
  private static final Translation2d FRONT_RIGHT_CORNER_POSITION = new Translation2d(0.36, -0.36);
  private static final double ROBOT_WIDTH_WITH_BUMPERS_METERS = 0.8382;
  private static final double ROBOT_LENGTH_WITH_BUMPERS_METERS = 0.8382;

  private static final double COUPLE_RATIO = 3.857142857142857; // MK5n's

  // FIXME: tune PID values for the angle and drive motors for the swerve modules, and characterize
  // the drivetrain with the SysId routines to update the feedforward constants

  /* Angle Motor PID Values */
  // The steer gains are the Tuner X Swerve Project Generator's defaults (corvus 27.0.0) for MK5n R2
  // modules with Kraken X44 steer motors, with voltage control. The generator calculates kV as 12 V
  // times the steer gear ratio divided by the steer motor's free speed (125.5 rotations per second
  // for a Kraken X44); the rest are fixed.
  private static final double ANGLE_KP = 100.0;
  private static final double ANGLE_KI = 0.0;
  private static final double ANGLE_KD = 0.5;
  private static final double ANGLE_KS = 0.1;
  private static final double ANGLE_KV = 2.49;
  private static final double ANGLE_KA = 0.0;

  /* Drive Motor PID Values */
  // The drive gains were measured on a 62 kg robot with MK5n R2 modules and Kraken X60 drive
  // motors, with torque-current control (from the SysId routines, and a manually tuned kP): the
  // generator only offers gains for voltage control. kA is mostly the robot's mass, so it scales
  // with MASS_KG.
  private static final double DRIVE_KP = 16.0;
  private static final double DRIVE_KI = 0.0;
  private static final double DRIVE_KD = 0.0;
  private static final double DRIVE_KS = 2.8277;
  private static final double DRIVE_KV = 0.060631;
  private static final double DRIVE_KA = 0.51114;

  // FIXME: determine maximum velocities empirically; with MK5n R2 modules and Kraken X60 drive
  // motors, the free speed is 5.12 m/s, and a 62 kg robot measured 4.94 m/s
  private static final double MAX_VELOCITY_MPS = 4.9;
  private static final double MAX_COAST_VELOCITY_MPS = 0.05;
  private static final double SLOW_MODE_MULTIPLIER = 0.75;

  // FIXME: specify the CAN bus of the robot's devices other than the swerve drivetrain's (e.g., a
  // CANivore's name). An empty string uses the default CAN bus, which on SystemCore is its CAN_S2
  // port. The swerve drivetrain is on CAN_S2 at CAN FD unless getSwerveCANBus is overridden, and
  // every device on a CAN FD bus must support CTRE's CAN FD.
  private static final String CAN_BUS_NAME = "";
  private static final CANBus CAN_BUS = new CANBus(CAN_BUS_NAME);

  // FIXME: add a CameraConfig for each of the robot's Northstar cameras (refer to
  // getCameraConfigs), specifying each camera's serial number, which Northstar uses as its device
  // id, and its location, which names it in alerts and logs (e.g., FL, FR, BL, BR)
  private static final String FL_CAMERA_SERIAL_NUMBER = "00000000";

  // the settings of a Basler daA1920-160um camera
  private static final int DAA1920_160UM_EXPOSURE = 3500;
  private static final double MONO_GAIN = 10;
  private static final double DAA1920_160UM_DENOISE = 1.0;

  // FIXME: update this with the actual transform from the robot to the camera
  private static final Transform3d ROBOT_TO_FL_CAMERA =
      new Transform3d(new Translation3d(0, 0, 0), new Rotation3d(0, 0, 0));

  // FIXME: update this with the pose at which the robot is placed to calibrate the camera's
  // transform (refer to Vision's "Calibrate Camera Transforms" button); this example places the
  // robot so that the camera faces tag 13
  private static final Pose3d FL_CAMERA_CALIBRATION_POSE =
      FieldConstants.defaultAprilTagType
          .getLayout()
          .getTagPose(13)
          .get()
          .transformBy(
              new Transform3d(
                  UnitConversions.inchesToMeters(51.0),
                  UnitConversions.inchesToMeters(-2.25),
                  -UnitConversions.inchesToMeters(21.75),
                  new Rotation3d(0, 0, UnitConversions.degreesToRadians(-90))));

  // FIXME: specify maximum velocity and acceleration and tune PID values for auto paths; these were
  // tuned on a robot with MK5n R2 modules
  private static final double AUTO_DRIVE_P_CONTROLLER = 3.5;
  private static final double AUTO_DRIVE_I_CONTROLLER = 0.0;
  private static final double AUTO_DRIVE_D_CONTROLLER = 0.0;
  private static final double AUTO_TURN_P_CONTROLLER = 5.0;
  private static final double AUTO_TURN_I_CONTROLLER = 0.0;
  private static final double AUTO_TURN_D_CONTROLLER = 0.0;
  // BLine's correction for how far the robot is from the path; 0 disables it
  private static final double AUTO_CROSS_TRACK_P_CONTROLLER = 0.8;
  private static final double AUTO_CROSS_TRACK_I_CONTROLLER = 0.0;
  private static final double AUTO_CROSS_TRACK_D_CONTROLLER = 0.0;

  // FIXME: tune PID values for drive to pose; these were tuned on a robot with MK5n R2 modules
  // Drive to Pose constants
  private static final double DRIVE_TO_POSE_DRIVE_KP = 6.0;
  private static final double DRIVE_TO_POSE_DRIVE_KD = 0.0;
  private static final double DRIVE_TO_POSE_THETA_KP = 6.0;
  private static final double DRIVE_TO_POSE_THETA_KI = 10.0;
  private static final double DRIVE_TO_POSE_THETA_KD = 0.0;
  private static final double DRIVE_TO_POSE_DRIVE_TOLERANCE_METERS = 0.06;
  private static final double DRIVE_TO_POSE_THETA_TOLERANCE_RADIANS = 0.02;
  private static final double DRIVE_TO_POSE_MAX_VELOCITY_MPS = 1.25;

  private static final double SQUARING_SPEED_MPS = 1.0;

  // FIXME: tune PID values for drive facing angle; these were tuned on a robot with MK5n R2
  // modules
  // Drive Facing Angle constants
  private static final double DRIVE_FACING_ANGLE_KP = 5.0;
  private static final double DRIVE_FACING_ANGLE_KD = 0.1;
  private static final double DRIVE_FACING_ANGLE_KI = 0.0;

  // FIXME: specify the number of LEDs in LEDs.ACTUAL_LENGTH

  @Override
  public boolean getPhoenix6Licensed() {
    // FIXME: return true if you have Phoenix 6 Pro license
    return false;
  }

  @Override
  public double getSwerveAngleKP() {
    return ANGLE_KP;
  }

  @Override
  public double getSwerveAngleKI() {
    return ANGLE_KI;
  }

  @Override
  public double getSwerveAngleKD() {
    return ANGLE_KD;
  }

  @Override
  public double getSwerveAngleKS() {
    return ANGLE_KS;
  }

  @Override
  public double getSwerveAngleKV() {
    return ANGLE_KV;
  }

  @Override
  public double getSwerveAngleKA() {
    return ANGLE_KA;
  }

  @Override
  public double getSwerveDriveKP() {
    return DRIVE_KP;
  }

  @Override
  public double getSwerveDriveKI() {
    return DRIVE_KI;
  }

  @Override
  public double getSwerveDriveKD() {
    return DRIVE_KD;
  }

  @Override
  public double getDriveKS() {
    return DRIVE_KS;
  }

  @Override
  public double getDriveKV() {
    return DRIVE_KV;
  }

  @Override
  public double getDriveKA() {
    return DRIVE_KA;
  }

  @Override
  public SwerveConstants getSwerveConstants() {
    // FIXME: specify the type of swerve module (MK4, MK4i, MK4n, and MK5n are supported)
    return SwerveConstants.MK5N_R2_CONSTANTS;
  }

  @Override
  public int[] getSwerveDriveMotorCANIDs() {
    return new int[] {
      FRONT_LEFT_MODULE_DRIVE_MOTOR,
      FRONT_RIGHT_MODULE_DRIVE_MOTOR,
      BACK_LEFT_MODULE_DRIVE_MOTOR,
      BACK_RIGHT_MODULE_DRIVE_MOTOR
    };
  }

  @Override
  public int[] getSwerveSteerMotorCANIDs() {
    return new int[] {
      FRONT_LEFT_MODULE_STEER_MOTOR,
      FRONT_RIGHT_MODULE_STEER_MOTOR,
      BACK_LEFT_MODULE_STEER_MOTOR,
      BACK_RIGHT_MODULE_STEER_MOTOR
    };
  }

  @Override
  public int[] getSwerveSteerEncoderCANIDs() {
    return new int[] {
      FRONT_LEFT_MODULE_STEER_ENCODER,
      FRONT_RIGHT_MODULE_STEER_ENCODER,
      BACK_LEFT_MODULE_STEER_ENCODER,
      BACK_RIGHT_MODULE_STEER_ENCODER
    };
  }

  @Override
  public double[] getSwerveSteerOffsetsRots() {
    return new double[] {
      FRONT_LEFT_MODULE_STEER_OFFSET_ROTS,
      FRONT_RIGHT_MODULE_STEER_OFFSET_ROTS,
      BACK_LEFT_MODULE_STEER_OFFSET_ROTS,
      BACK_RIGHT_MODULE_STEER_OFFSET_ROTS
    };
  }

  @Override
  public int getGyroCANID() {
    return GYRO_ID;
  }

  @Override
  public Pigeon2Configuration getPigeonConfigForSwerveDrivetrain() {
    // FIXME: specify how the Pigeon is mounted; for example, for a Pigeon mounted upside down:
    // new Pigeon2Configuration().withMountPose(new MountPoseConfigs().withMountPoseRoll(-180.0))
    return new Pigeon2Configuration();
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
  public double getRobotMaxVelocityMPS() {
    return MAX_VELOCITY_MPS;
  }

  @Override
  public double getRobotSlowModeMultiplier() {
    return SLOW_MODE_MULTIPLIER;
  }

  @Override
  public double getRobotMaxCoastVelocityMPS() {
    return MAX_COAST_VELOCITY_MPS;
  }

  @Override
  public double getAutoDriveKP() {
    return AUTO_DRIVE_P_CONTROLLER;
  }

  @Override
  public double getAutoDriveKI() {
    return AUTO_DRIVE_I_CONTROLLER;
  }

  @Override
  public double getAutoDriveKD() {
    return AUTO_DRIVE_D_CONTROLLER;
  }

  @Override
  public double getAutoTurnKP() {
    return AUTO_TURN_P_CONTROLLER;
  }

  @Override
  public double getAutoTurnKI() {
    return AUTO_TURN_I_CONTROLLER;
  }

  @Override
  public double getAutoTurnKD() {
    return AUTO_TURN_D_CONTROLLER;
  }

  @Override
  public double getAutoCrossTrackKP() {
    return AUTO_CROSS_TRACK_P_CONTROLLER;
  }

  @Override
  public double getAutoCrossTrackKI() {
    return AUTO_CROSS_TRACK_I_CONTROLLER;
  }

  @Override
  public double getAutoCrossTrackKD() {
    return AUTO_CROSS_TRACK_D_CONTROLLER;
  }

  @Override
  public double getMassKG() {
    return MASS_KG;
  }

  @Override
  public double getMomentOfInertiaKGMM() {
    return MOI;
  }

  @Override
  public double getWheelCOF() {
    return WHEEL_COEFFICIENT_OF_FRICTION;
  }

  @Override
  public String getCANBusName() {
    return CAN_BUS_NAME;
  }

  @Override
  public CANBus getCANBus() {
    return CAN_BUS;
  }

  @Override
  public int getBFGCANID() {
    // FIXME: return the CAN ID of the robot's Battery Fuel Gauge, if it has one (-1 means that it
    // doesn't); it's on SystemCore's CAN_S0 port unless getBFGCANPort is overridden
    return -1;
  }

  @Override
  public CameraConfig[] getCameraConfigs() {
    return new CameraConfig[] {
      CameraConfig.builder()
          .robotToCameraTransform(ROBOT_TO_FL_CAMERA)
          .poseForRobotToCameraTransformCalibration(FL_CAMERA_CALIBRATION_POSE)
          .id(FL_CAMERA_SERIAL_NUMBER)
          .location("FL")
          .width(1800)
          .height(1200)
          .exposure(DAA1920_160UM_EXPOSURE)
          .gain(MONO_GAIN)
          .denoise(DAA1920_160UM_DENOISE)
          .stdDevFactor(1.0)
          .build(),
    };
  }

  @Override
  public double getDriveToPoseDriveXKP() {
    return DRIVE_TO_POSE_DRIVE_KP;
  }

  @Override
  public double getDriveToPoseDriveYKP() {
    return DRIVE_TO_POSE_DRIVE_KP;
  }

  @Override
  public double getDriveToPoseDriveXKD() {
    return DRIVE_TO_POSE_DRIVE_KD;
  }

  @Override
  public double getDriveToPoseDriveYKD() {
    return DRIVE_TO_POSE_DRIVE_KD;
  }

  @Override
  public double getDriveToPoseThetaKI() {
    return DRIVE_TO_POSE_THETA_KI;
  }

  @Override
  public double getDriveToPoseThetaKP() {
    return DRIVE_TO_POSE_THETA_KP;
  }

  @Override
  public double getDriveToPoseThetaKD() {
    return DRIVE_TO_POSE_THETA_KD;
  }

  @Override
  public double getDriveToPoseDriveMaxVelocityMPS() {
    return DRIVE_TO_POSE_MAX_VELOCITY_MPS;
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
  public double getMoveToPathFinalVelocityMPS() {
    return SQUARING_SPEED_MPS;
  }

  @Override
  public double getDriveFacingAngleThetaKP() {
    return DRIVE_FACING_ANGLE_KP;
  }

  @Override
  public double getDriveFacingAngleThetaKI() {
    return DRIVE_FACING_ANGLE_KI;
  }

  @Override
  public double getDriveFacingAngleThetaKD() {
    return DRIVE_FACING_ANGLE_KD;
  }

  @Override
  public LED_HARDWARE getLEDHardware() {
    return LED_HARDWARE.SYSTEMCORE;
  }

  @Override
  public SWERVE_CONTROL_MODE getSwerveSteerControlMode() {
    return SWERVE_CONTROL_MODE.VOLTAGE;
  }

  @Override
  public SWERVE_CONTROL_MODE getSwerveDriveControlMode() {
    return SWERVE_CONTROL_MODE.TORQUE_CURRENT_FOC;
  }

  @Override
  public double getAzimuthSteerCouplingRatio() {
    return COUPLE_RATIO;
  }
}
