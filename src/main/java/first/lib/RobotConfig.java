package first.lib;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.CANBus.CANSpeed;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.pathplanner.lib.config.ModuleConfig;
import first.lib.phoenix6.Phoenix6Util;
import first.lib.swerve_drivetrain.swerve.SwerveConstants;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.system.DCMotor;
import org.wpilib.util.Alert;

@java.lang.SuppressWarnings({"java:S3010", "java:S3400"})
public abstract class RobotConfig {

  private static RobotConfig robotConfig;

  /**
   * Returns the singleton instance of the RobotConfig object.
   *
   * @return the singleton instance of the RobotConfig object
   */
  public static RobotConfig getInstance() {
    return robotConfig;
  }

  protected RobotConfig() {
    RobotConfig.robotConfig = this;
  }

  /**
   * Returns if the CANivore and/or CTRE CAN devices are licensed and have access to Phoenix 6 Pro
   * features.
   *
   * @return true if the CANivore and/or CTRE CAN devices are licensed and have access to Phoenix 6
   *     Pro features
   */
  public boolean getPhoenix6Licensed() {
    return false;
  }

  /**
   * Returns the type of drivetrain for this robot. This is used to determine which drivetrain
   * subsystem to expect. Defaults to {@link DRIVETRAIN_TYPE#SWERVE}.
   *
   * @return the type of drivetrain for this robot
   */
  public DRIVETRAIN_TYPE getDrivetrainType() {
    return DRIVETRAIN_TYPE.SWERVE;
  }

  /**
   * Returns the proportional constant for the PID controller for the angle motor on the swerve
   * module. Defaults to 0.
   *
   * @return the proportional constant for the PID controller for the angle motor on the swerve
   *     module
   */
  public double getSwerveAngleKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the PID controller for the angle motor on the swerve module.
   * Defaults to 0.
   *
   * @return the integral constant for the PID controller for the angle motor on the swerve module
   */
  public double getSwerveAngleKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the PID controller for the angle motor on the swerve
   * module. Defaults to 0.
   *
   * @return the derivative constant for the PID controller for the angle motor on the swerve module
   */
  public double getSwerveAngleKD() {
    return 0.0;
  }

  /*
   * Returns the voltage needed to overcome the swerve module's static friction. Defaults to 0.
   * This constant will be provided directly to the hardware. Therefore, the units must be that
   * as expected by the hardware.
   *
   * @return the voltage needed to overcome the swerve module's static friction
   */
  public double getSwerveAngleKS() {
    return 0.0;
  }

  /**
   * Returns the voltage needed to hold (or "cruise") at a given constant velocity. Defaults to 0.
   * This constant will be provided directly to the hardware. Therefore, the units must be that as
   * expected by the hardware.
   *
   * @return the voltage needed to hold (or "cruise") at a given constant velocity
   */
  public double getSwerveAngleKV() {
    return 0.0;
  }

  /**
   * Returns the voltage needed to induce a given acceleration in the motor shaft. Defaults to 0.
   * This constant will be provided directly to the hardware. Therefore, the units must be that as
   * expected by the hardware.
   *
   * @return the voltage needed to induce a given acceleration in the motor shaft
   */
  public double getSwerveAngleKA() {
    return 0.0;
  }

  /**
   * Returns the proportional constant for the PID controller for the drive motor on the swerve
   * module. Defaults to 0.
   *
   * @return the proportional constant for the PID controller for the drive motor on the swerve
   *     module
   */
  public double getSwerveDriveKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the PID controller for the drive motor on the swerve module.
   * Defaults to 0.
   *
   * @return the integral constant for the PID controller for the drive motor on the swerve module
   */
  public double getSwerveDriveKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the PID controller for the drive motor on the swerve
   * module. Defaults to 0.
   *
   * @return the derivative constant for the PID controller for the drive motor on the swerve module
   */
  public double getSwerveDriveKD() {
    return 0.0;
  }

  /**
   * Returns the voltage needed to overcome the drivetrain's static friction. Defaults to 0. This
   * constant will be provided directly to the hardware. Therefore, the units must be that as
   * expected by the hardware.
   *
   * @return the voltage needed to overcome the drivetrain's static friction
   */
  public double getDriveKS() {
    return 0.0;
  }

  /**
   * Returns the voltage needed to hold (or "cruise") at a given constant velocity. Defaults to 0.
   * This constant will be provided directly to the hardware. Therefore, the units must be that as
   * expected by the hardware.
   *
   * @return the voltage needed to hold (or "cruise") at a given constant velocity
   */
  public double getDriveKV() {
    return 0.0;
  }

  /**
   * Returns the voltage needed to induce a given acceleration in the motor shaft. Defaults to 0.
   * This constant will be provided directly to the hardware. Therefore, the units must be that as
   * expected by the hardware.
   *
   * @return the voltage needed to induce a given acceleration in the motor shaft
   */
  public double getDriveKA() {
    return 0.0;
  }

  /**
   * Returns the swerve type for this robot. Must be overridden.
   *
   * @return the swerve type for this robot
   */
  public abstract SwerveConstants getSwerveConstants();

  /**
   * Returns the swerve type for the front modules for this robot. Defaults to the swerve type
   * returned by getSwerveConstants().
   *
   * @return the swerve type for the front modules for this robot
   */
  public SwerveConstants getFrontSwerveConstants() {
    return getSwerveConstants();
  }

  /**
   * Returns the swerve type for the back modules for this robot. Defaults to the swerve type
   * returned by getSwerveConstants().
   *
   * @return the swerve type for the back modules for this robot
   */
  public SwerveConstants getBackSwerveConstants() {
    return getSwerveConstants();
  }

  /**
   * Returns the CAN IDs for the swerve modules' drive motors in the order of front left, front
   * right, back left, and back right. Must be overridden.
   *
   * @return the CAN IDs for the swerve modules' drive motors in the order of front left, front
   *     right, back left, and back right
   */
  public abstract int[] getSwerveDriveMotorCANIDs();

  /**
   * Returns the CAN IDs for the swerve modules' angle motors in the order of front left, front
   * right, back left, and back right. Must be overridden.
   *
   * @return the CAN IDs for the swerve modules' angle motors in the order of front left, front
   *     right, back left, and back right
   */
  public abstract int[] getSwerveSteerMotorCANIDs();

  /**
   * Returns the CAN IDs for the swerve modules' angle encoders in the order of front left, front
   * right, back left, and back right. Must be overridden.
   *
   * @return the CAN IDs for the swerve modules' angle encoders in the order of front left, front
   *     right, back left, and back right
   */
  public abstract int[] getSwerveSteerEncoderCANIDs();

  /**
   * Returns the swerve module offsets, in units of rotations, in the order of front left, front
   * right, back left, and back right. Must be overridden.
   *
   * @return the swerve module offsets, in units of rotations, in the order of front left, front
   *     right, back left, and back right
   */
  public abstract double[] getSwerveSteerOffsetsRots();

  /**
   * Returns the CAN ID for the robot's gyro sensor. Must be overridden.
   *
   * @return the CAN ID for the robot's gyro sensor
   */
  public abstract int getGyroCANID();

  /**
   * Returns the trackwidth (i.e., the center-to-center distance between the left and right wheels)
   * of the robot in meters. Must be overridden.
   *
   * @return the trackwidth (i.e., the center-to-center distance between the left and right wheels)
   *     of the robot in meters
   */
  public abstract double getTrackwidthMeters();

  /**
   * Returns the wheelbase (i.e., the center-to-center distance between the front and back wheels)
   * of the robot in meters. Must be overridden.
   *
   * @return the wheelbase (i.e., the center-to-center distance between the front and back wheels)
   *     of the robot in meters
   */
  public abstract double getWheelbaseMeters();

  /**
   * Returns the radius of the wheels on the robot in meters. Must be overridden.
   *
   * @return the radius of the wheels on the robot in meters
   */
  public abstract double getWheelRadiusMeters();

  /**
   * Returns the swerve drive kinematics object for the robot. The geometry and coordinate systems
   * can be confusing. Refer to this document for a detailed explanation:
   * https://docs.google.com/document/d/17dg5cIfqVOlQTTbo2ust4QxTZlUoPNzuBu2oe58Ov84/edit#heading=h.x4ppzp81ed1
   *
   * @return the swerve drive kinematics object for the robot
   */
  public SwerveDriveKinematics getSwerveDriveKinematics() {
    return new SwerveDriveKinematics(getSwerveModulePositions());
  }

  /**
   * Returns the differential drive kinematics object for the robot. This is used for differential
   * drive robots.
   *
   * @return the differential drive kinematics object for the robot
   */
  public DifferentialDriveKinematics getDifferentialDriveKinematics() {
    return new DifferentialDriveKinematics(getTrackwidthMeters());
  }

  /**
   * Returns the positions of the swerve modules on the robot. The positions are relative to the
   * center of the robot. The order is front left, front right, back left, and back right.
   *
   * @return the positions of the swerve modules on the robot
   */
  public Translation2d[] getSwerveModulePositions() {
    return new Translation2d[] {
      // Front left
      new Translation2d(getWheelbaseMeters() / 2.0, getTrackwidthMeters() / 2.0),
      // Front right
      new Translation2d(getWheelbaseMeters() / 2.0, getTrackwidthMeters() / -2.0),
      // Back left
      new Translation2d(getWheelbaseMeters() / -2.0, getTrackwidthMeters() / 2.0),
      // Back right
      new Translation2d(getWheelbaseMeters() / -2.0, getTrackwidthMeters() / -2.0)
    };
  }

  /**
   * Returns the position of the front left corner of the robot. Defaults to the center of the
   * robot.
   *
   * @return the position of the front left corner of the robot
   */
  public Translation2d getFrontRightCornerPosition() {
    return new Translation2d(0.0, 0.0);
  }

  /**
   * Returns the robot's width, including bumpers, in meters. Defaults to 0.
   *
   * @return the robot's width, including bumpers, in meters
   */
  public double getRobotWidthWithBumpersMeters() {
    return 0.0;
  }

  /**
   * Returns the robot's length, including bumpers, in meters. Defaults to 0.
   *
   * @return the robot's length, including bumpers, in meters
   */
  public double getRobotLengthWithBumpersMeters() {
    return 0.0;
  }

  /**
   * Returns the configurations of the cameras used by the vision subsystem. Defaults to an empty
   * array specifying no cameras.
   *
   * @return the configurations of the cameras used by the vision subsystem
   */
  public CameraConfig[] getCameraConfigs() {
    return new CameraConfig[] {};
  }

  /**
   * Returns the maximum translational velocity of the robot in meters per second. This is a measure
   * of how fast the robot should be able to drive in a straight line. Must be overridden.
   *
   * @return the maximum velocity of the robot in meters per second
   */
  public abstract double getRobotMaxVelocityMPS();

  /**
   * Returns the maximum translational acceleration, in meters per second squared, for the robot
   * when driving with acceleration limiting enabled. Defaults to twice the robot's maximum
   * velocity.
   *
   * @return the maximum translational acceleration, in meters per second squared, for the robot
   *     when driving with acceleration limiting enabled
   */
  public double getRobotMaxAccelerationWhenLimitedMPSPS() {
    return getRobotMaxVelocityMPS() * 2.0;
  }

  /**
   * Returns the multiplier for when the robot is in slow mode. Defaults to 1 (no effect in slow
   * mode).
   *
   * @return the multiplier for when the robot is in slow mode
   */
  public double getRobotSlowModeMultiplier() {
    return 1.0;
  }

  /**
   * The maximum angular velocity of the robot in radians per second. This is a measure of how fast
   * the robot can rotate in place. By default it is calculated based on the maximum velocity and
   * the robot's geometry.
   *
   * @return the maximum angular velocity of the robot in radians per second
   */
  public double getRobotMaxAngularVelocityRPS() {
    return getRobotMaxVelocityMPS()
        / Math.hypot(getTrackwidthMeters() / 2.0, getWheelbaseMeters() / 2.0);
  }

  /**
   * Returns the maximum rotational acceleration, in radians per second squared, for the robot when
   * driving with acceleration limiting enabled. Defaults to the acceleration derived from the
   * maximum translational acceleration and the robot's geometry.
   *
   * @return the maximum rotational acceleration, in radians per second squared, for the robot when
   *     driving with acceleration limiting enabled
   */
  public double getRobotMaxAngularAccelerationWhenLimitedRPSPS() {
    return getRobotMaxAccelerationWhenLimitedMPSPS()
        / Math.hypot(getTrackwidthMeters() / 2.0, getWheelbaseMeters() / 2.0);
  }

  /**
   * Returns the maximum velocity, in meters per second, at which the robot can be moving while
   * disabled before the drive motors are changed from brake to coast mode. Defaults to 0.
   *
   * @return the maximum velocity, in meters per second, at which the robot can be moving while
   *     disabled before the drive motors are changed from brake to coast mode
   */
  public double getRobotMaxCoastVelocityMPS() {
    return 0.0;
  }

  /**
   * Returns the proportional constant for the translation PID controller used when following
   * autonomous paths with either PathPlanner or BLine. Defaults to 0.
   *
   * <p>PathPlanner and BLine use the translation gains differently, so tune them for the one the
   * robot uses:
   *
   * <ul>
   *   <li>PathPlanner applies them to the robot's x and y position errors (meters) from the
   *       trajectory's target pose to correct the trajectory's velocity (meters per second).
   *   <li>BLine applies them to the distance remaining along the path (meters) to determine the
   *       robot's speed (meters per second); there is no trajectory velocity to correct.
   * </ul>
   *
   * <p>When tuning mode is enabled, changes to the translation gains affect BLine but not
   * PathPlanner, which is configured once at startup.
   *
   * @return the proportional constant for the translation PID controller used when following
   *     autonomous paths
   */
  public double getAutoDriveKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the translation PID controller used when following autonomous
   * paths with either PathPlanner or BLine. See {@link #getAutoDriveKP()} for how each uses the
   * translation gains. Defaults to 0.
   *
   * @return the integral constant for the translation PID controller used when following autonomous
   *     paths
   */
  public double getAutoDriveKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the translation PID controller used when following
   * autonomous paths with either PathPlanner or BLine. See {@link #getAutoDriveKP()} for how each
   * uses the translation gains. Defaults to 0.
   *
   * @return the derivative constant for the translation PID controller used when following
   *     autonomous paths
   */
  public double getAutoDriveKD() {
    return 0.0;
  }

  /**
   * Returns the proportional constant for the rotation PID controller used when following
   * autonomous paths with either PathPlanner or BLine. Defaults to 0.
   *
   * <p>Both apply the rotation gains to the robot's heading error (radians) to determine a
   * rotational velocity (radians per second), but they use it differently, so tune them for the one
   * the robot uses:
   *
   * <ul>
   *   <li>PathPlanner adds it to the trajectory's rotational velocity as a correction.
   *   <li>BLine uses it as the robot's rotational velocity while turning toward the path's rotation
   *       targets; there is no trajectory velocity to correct.
   * </ul>
   *
   * <p>When tuning mode is enabled, changes to the rotation gains affect BLine but not PathPlanner,
   * which is configured once at startup.
   *
   * @return the proportional constant for the rotation PID controller used when following
   *     autonomous paths
   */
  public double getAutoTurnKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the rotation PID controller used when following autonomous
   * paths with either PathPlanner or BLine. See {@link #getAutoTurnKP()} for how each uses the
   * rotation gains. Defaults to 0.
   *
   * @return the integral constant for the rotation PID controller used when following autonomous
   *     paths
   */
  public double getAutoTurnKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the rotation PID controller used when following autonomous
   * paths with either PathPlanner or BLine. See {@link #getAutoTurnKP()} for how each uses the
   * rotation gains. Defaults to 0.
   *
   * @return the derivative constant for the rotation PID controller used when following autonomous
   *     paths
   */
  public double getAutoTurnKD() {
    return 0.0;
  }

  /**
   * Returns the proportional constant for the BLine cross-track PID controller, which keeps the
   * robot on the line between the waypoints of a BLine path while following it. The controller's
   * input is the robot's perpendicular distance from that line, in meters; its output is a velocity
   * back toward the line, in meters per second. Not used by PathPlanner. Defaults to 0.
   *
   * @return the proportional constant for the BLine cross-track PID controller
   */
  public double getAutoCrossTrackKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the BLine cross-track PID controller, which keeps the robot
   * on the line between the waypoints of a BLine path while following it. The controller's input is
   * the robot's perpendicular distance from that line, in meters; its output is a velocity back
   * toward the line, in meters per second. Not used by PathPlanner. Defaults to 0.
   *
   * @return the integral constant for the BLine cross-track PID controller
   */
  public double getAutoCrossTrackKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the BLine cross-track PID controller, which keeps the robot
   * on the line between the waypoints of a BLine path while following it. The controller's input is
   * the robot's perpendicular distance from that line, in meters; its output is a velocity back
   * toward the line, in meters per second. Not used by PathPlanner. Defaults to 0.
   *
   * @return the derivative constant for the BLine cross-track PID controller
   */
  public double getAutoCrossTrackKD() {
    return 0.0;
  }

  /**
   * Returns the robot's configuration as specified in the PathPlanner GUI.
   *
   * @return
   * @throws IOException
   * @throws ParseException
   */
  public com.pathplanner.lib.config.RobotConfig getPathPlannerRobotConfig() {
    return new com.pathplanner.lib.config.RobotConfig(
        getMassKG(),
        getMomentOfInertiaKGMM(),
        new ModuleConfig(
            getWheelRadiusMeters(),
            getRobotMaxVelocityMPS(),
            getWheelCOF(),
            DCMotor.getKrakenX60(1).withReduction(getSwerveConstants().getDriveGearRatio()),
            SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT,
            1),
        getSwerveModulePositions());
  }

  /**
   * Returns the mass of the robot. Defaults to 50 kg.
   *
   * @return the mass of the robot
   */
  public double getMassKG() {
    return 50.0;
  }

  /**
   * Returns the moment of inertia of the robot. Defaults to 6.0 kg*m^2.
   *
   * @return the moment of inertia of the robot
   */
  public double getMomentOfInertiaKGMM() {
    return 6.0;
  }

  /**
   * Returns the coefficient of friction for the robot's wheels. Defaults to 1.2.
   *
   * @return the coefficient of friction for the robot's wheels
   */
  public double getWheelCOF() {
    return 1.2;
  }

  /**
   * Returns the name of CAN FD (CANivore) bus. Defaults to "" which is for the default (non-FD) CAN
   * bus)
   *
   * @return the name of CAN FD (CANivore) bus
   */
  public String getCANBusName() {

    return "";
  }

  /**
   * Returns the CAN bus of the swerve drivetrain's devices: its drive and steer motors, its steer
   * encoders, and its Pigeon. Defaults to SystemCore's CAN_S2 port at CAN FD speed, which is the
   * only SystemCore CAN port that supports CAN FD (refer to getSystemcoreCANFDBus). CAN FD carries
   * the drivetrain's signals at the odometry frequency (refer to getOdometryUpdateFrequency) and
   * the drive motors' dynamic current limits, which are ignored on CAN 2.0. Override to use a
   * CANivore.
   *
   * @return the CAN bus of the swerve drivetrain's devices
   */
  public CANBus getSwerveCANBus() {
    return getSystemcoreCANFDBus();
  }

  // SystemCore's CAN_S2 port, which is set to CAN FD speed the first time that it is requested
  private static CANBus systemcoreCANFDBus = null;
  private static final Alert systemcoreCANSpeedAlert =
      new Alert("systemcoreCANSpeed", "", Alert.Level.HIGH);

  /**
   * Returns SystemCore's CAN_S2 port, set to CAN FD speed. The speed is set the first time this
   * method is invoked; Phoenix requires that to happen before any device on the bus is constructed.
   * So, a robot config must get the bus from this method rather than constructing it.
   *
   * <p>Every device on the bus must support CTRE's CAN FD; for example, REV's devices don't.
   *
   * @return SystemCore's CAN_S2 port at CAN FD speed
   */
  protected static synchronized CANBus getSystemcoreCANFDBus() {
    if (systemcoreCANFDBus == null) {
      Phoenix6Util.checkError(
          CANBus.setSystemcoreCANSpeed(CANPort.CAN_S2, CANSpeed.CANFD_CTRE),
          "failed to set SystemCore's CAN_S2 port to CAN FD; the drivetrain runs at CAN 2.0:",
          systemcoreCANSpeedAlert);
      systemcoreCANFDBus = new CANBus(CANPort.CAN_S2);
    }
    return systemcoreCANFDBus;
  }

  /**
   * Returns a reference the CAN bus of the robot's devices other than the swerve drivetrain's
   * (refer to getSwerveCANBus). Defaults to the system's default CAN bus, which on SystemCore is
   * its CAN_S2 port.
   *
   * @return the CAN bus of the robot's devices other than the swerve drivetrain's
   */
  public CANBus getCANBus() {

    return new CANBus();
  }

  /**
   * Returns the CAN ID of the Playing With Fusion Battery Fuel Gauge (BFG). Defaults to -1, which
   * indicates that the robot doesn't have a BFG.
   *
   * @return the CAN ID of the BFG, or -1 if the robot doesn't have one
   */
  public int getBFGCANID() {
    return -1;
  }

  /**
   * Returns the CAN port to which the Playing With Fusion Battery Fuel Gauge (BFG) is connected.
   * Defaults to CAN_S0. Only used if the robot has a BFG (i.e., {@link #getBFGCANID()} isn't -1).
   *
   * @return the CAN port to which the BFG is connected
   */
  public CANPort getBFGCANPort() {
    return CANPort.CAN_S0;
  }

  /**
   * Returns the the proportional constant for the PID controller for translational motion in the x
   * direction in the frame of the target pose when driving to a specific pose. Defaults to 0.
   *
   * @return the proportional constant for the PID controller for translational motion when driving
   *     to a specific pose
   */
  public double getDriveToPoseDriveXKP() {
    return 0.0;
  }

  /**
   * Returns the the proportional constant for the PID controller for translational motion in the y
   * direction in the frame of the target pose when driving to a specific pose. Defaults to 0.
   *
   * @return the proportional constant for the PID controller for translational motion when driving
   *     to a specific pose
   */
  public double getDriveToPoseDriveYKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the PID controller for translational motion in the x
   * direction in the frame of the target pose when driving to a specific pose. Defaults to 0.
   *
   * @return the integral constant for the PID controller for translational motion when driving to a
   *     specific pose
   */
  public double getDriveToPoseDriveXKI() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the PID controller for translational motion in the x
   * direction in the frame of the target pose when driving to a specific pose. Defaults to 0.
   *
   * @return the integral constant for the PID controller for translational motion when driving to a
   *     specific pose
   */
  public double getDriveToPoseDriveYKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the PID controller for translational motion in the x
   * direction in the frame of the target pose when driving to a specific pose. Defaults to 0.
   *
   * @return the derivative constant for the PID controller for translational motion when driving to
   *     a specific pose
   */
  public double getDriveToPoseDriveXKD() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the PID controller for translational motion in the x
   * direction in the frame of the target pose when driving to a specific pose. Defaults to 0.
   *
   * @return the derivative constant for the PID controller for translational motion when driving to
   *     a specific pose
   */
  public double getDriveToPoseDriveYKD() {
    return 0.0;
  }

  /**
   * Returns the proportional constant for the PID controller for rotational motion when driving to
   * a specific pose. Defaults to 0.
   *
   * @return the proportional constant for the PID controller for rotational motion when driving to
   *     a specific pose
   */
  public double getDriveToPoseThetaKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the PID controller for rotational motion when driving to a
   * specific pose. Defaults to 0.
   *
   * @return the integral constant for the PID controller for rotational motion when driving to a
   *     specific pose
   */
  public double getDriveToPoseThetaKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the PID controller for rotational motion when driving to a
   * specific pose. Defaults to 0.
   *
   * @return the derivative constant for the PID controller for rotational motion when driving to a
   *     specific pose
   */
  public double getDriveToPoseThetaKD() {
    return 0.0;
  }

  /**
   * Returns the maximum translational speed, in meters per second, for the robot during the
   * drive-to-pose command. Defaults to the robot's maximum velocity.
   *
   * @return the maximum translational speed, in meters per second, for the robot during the
   *     drive-to-pose command
   */
  public double getDriveToPoseDriveMaxVelocityMPS() {
    return getRobotMaxVelocityMPS();
  }

  /**
   * Returns the maximum translational acceleration, in meters per second squared, for the robot
   * during the drive-to-pose command. Defaults to twice the robot's maximum velocity.
   *
   * @return the maximum translational acceleration, in meters per second squared, for the robot
   *     during the drive-to-pose command
   */
  public double getDriveToPoseDriveMaxAccelerationMPSPS() {
    return getRobotMaxVelocityMPS() * 2.0;
  }

  /**
   * Returns the maximum rotational speed, in radians per second, for the robot during the
   * drive-to-pose command. Defaults to the velocity derived from the maximum translational speed
   * and hte robot's geometry.
   *
   * @return the maximum rotational speed, in radians per second, for the robot during the
   *     drive-to-pose command
   */
  public double getDriveToPoseTurnMaxVelocityRPS() {
    return getDriveToPoseDriveMaxVelocityMPS()
        / Math.hypot(getTrackwidthMeters() / 2.0, getWheelbaseMeters() / 2.0);
  }

  /**
   * Returns the maximum rotational acceleration, in radians per second squared, for the robot
   * during the drive-to-pose command. Defaults to the acceleration derived from the maximum
   * translational acceleration and the robot's geometry.
   *
   * @return the maximum rotational acceleration, in radians per second squared, for the robot
   *     during the drive-to-pose command
   */
  public double getDriveToPoseTurnMaxAccelerationRPSPS() {
    return getDriveToPoseDriveMaxAccelerationMPSPS()
        / Math.hypot(getTrackwidthMeters() / 2.0, getWheelbaseMeters() / 2.0);
  }

  /**
   * Returns the tolerance, in meters, for which the robot's position is considered at the specified
   * pose during the drive-to-pose command. Defaults to 0.
   *
   * @return the tolerance, in meters, for which the robot's position is considered at the specified
   *     pose during the drive-to-pose command
   */
  public double getDriveToPoseDriveToleranceMeters() {
    return 0.0;
  }

  /**
   * Returns the tolerance, in radians, for which the robot's heading is considered at the specified
   * pose during the drive-to-pose command. Defaults to 0.
   *
   * @return the tolerance, in radians, for which the robot's heading is considered at the specified
   *     pose during the drive-to-pose command
   */
  public double getDriveToPoseThetaToleranceRad() {
    return 0.0;
  }

  /**
   * Returns the velocity, in meters per second, of the robot when driving into a field element
   * during a move-to-pose command. Defaults to 0.
   *
   * @return the velocity, in meters per second, of the robot when driving into a field element
   *     during a move-to-pose command
   */
  public double getMoveToPathFinalVelocityMPS() {
    return 0.0;
  }

  /**
   * Returns the proportional constant for the PID controller for rotational motion when driving
   * facing angle. See TeleopSwerve for more information. Defaults to 0.
   *
   * @return the proportional constant for the PID controller for rotational motion when driving
   *     facing angle
   */
  public double getDriveFacingAngleThetaKP() {
    return 0.0;
  }

  /**
   * Returns the integral constant for the PID controller for rotational motion when driving facing
   * angle. See TeleopSwerve for more information. Defaults to 0.
   *
   * @return the integral constant for the PID controller for rotational motion when driving facing
   *     angle
   */
  public double getDriveFacingAngleThetaKI() {
    return 0.0;
  }

  /**
   * Returns the derivative constant for the PID controller for rotational motion when driving
   * facing angle. See TeleopSwerve for more information. Defaults to 0.
   *
   * @return the derivative constant for the PID controller for rotational motion when driving
   *     facing angle
   */
  public double getDriveFacingAngleThetaKD() {
    return 0.0;
  }

  /**
   * Returns the frequency at which the robot's odometry will be updated. Defaults to 250 Hz. This
   * value needs to match the hardware-specific Drivetrain code. For the DrivetrainIOCTRE class, the
   * value is 250 Hz; the DrivetrainIOGeneric class, 50 Hz.
   *
   * @return the frequency at which the robot's odometry will be updated
   */
  public double getOdometryUpdateFrequency() {
    return 250.0;
  }

  /**
   * Returns the Pigeon2 configuration for the swerve drivetrain. Defaults to an empty
   * configuration, which means the Pigeon2 is mounted in the default orientation.
   *
   * @return the Pigeon2 configuration for the swerve drivetrain
   */
  public Pigeon2Configuration getPigeonConfigForSwerveDrivetrain() {
    return new Pigeon2Configuration();
  }

  /**
   * Returns the hardware driving the LEDs. Defaults to SYSTEMCORE for an LED strip connected to one
   * of SystemCore's SMART I/O ports and driven by WPILib's AddressableLED class.
   */
  public LED_HARDWARE getLEDHardware() {
    return LED_HARDWARE.SYSTEMCORE;
  }

  public enum LED_HARDWARE {
    SYSTEMCORE,
    CANDLE
  }

  /*
   * Returns the swerve control mode. Defaults to voltage. For the DrivetrainIOGeneric class, only
   * VOLTAGE is supported. For the DrivetrainIOCTRE class, TORQUE_CURRENT_FOC is also supported with
   * Phoenix Pro.
   * Returns the swerve control mode for the steer motor. Defaults to voltage. For the
   * DrivetrainIOGeneric class, only VOLTAGE is supported. For the DrivetrainIOCTRE class,
   * TORQUE_CURRENT_FOC is also supported with Phoenix Pro.
   *
   * @return the swerve control mode
   */
  public SWERVE_CONTROL_MODE getSwerveSteerControlMode() {
    return SWERVE_CONTROL_MODE.VOLTAGE;
  }

  /**
   * Returns the drive control mode for the drive motor. Defaults to voltage. For the
   * DrivetrainIOGeneric class, only VOLTAGE is supported. For the DrivetrainIOCTRE class,
   * TORQUE_CURRENT_FOC is also supported with Phoenix Pro.
   *
   * @return the swerve control mode
   */
  public SWERVE_CONTROL_MODE getSwerveDriveControlMode() {
    return SWERVE_CONTROL_MODE.VOLTAGE;
  }

  /**
   * Returns the azimuth steer coupling ratio for the swerve drivetrain. Defaults to 0.
   *
   * @return the azimuth steer coupling ratio for the swerve drivetrain
   */
  public double getAzimuthSteerCouplingRatio() {
    return 0.0;
  }

  public enum DRIVETRAIN_TYPE {
    DIFFERENTIAL,
    SWERVE
  }

  public enum SWERVE_CONTROL_MODE {
    VOLTAGE,
    TORQUE_CURRENT_FOC
  }

  /**
   * Configuration for a camera used by the vision subsystem.
   *
   * <p>It contains the following fields:
   *
   * <ul>
   *   <li>robotToCameraTransform: The transform from the robot to the camera. (required)
   *   <li>poseForRobotToCameraTransformCalibration: The pose used for calibrating the robot to
   *       camera transform empirically.
   *   <li>id: The identifier for the camera. (required; specify the serial number of Basler cameras
   *       and the camera name for PhotonVision cameras)
   *   <li>location: The physical location of the camera on the robot; also used as part of the path
   *       in Network Tables. (required)
   *   <li>width: The width of the camera image in pixels. (required for Basler cameras)
   *   <li>height: The height of the camera image in pixels. (required for Basler cameras)
   *   <li>autoExposure: The auto exposure setting for the camera. (default: 0)
   *   <li>exposure: The exposure setting for the camera. (required for Basler cameras)
   *   <li>gain: The gain setting for the camera. (required for Basler cameras)
   *   <li>denoise: The denoise setting for the camera. (required for Basler cameras)
   *   <li>stdDevFactor: The standard deviation factor for filtering. (required; suggested: 1.0)
   * </ul>
   */
  public record CameraConfig(
      Transform3d robotToCameraTransform,
      Pose3d poseForRobotToCameraTransformCalibration,
      String id,
      String location,
      int width,
      int height,
      int autoExposure,
      int exposure,
      double gain,
      double denoise,
      double stdDevFactor,
      double cameraBalanceRed,
      double cameraBalanceBlue) {

    /**
     * Returns a builder for a {@link CameraConfig}. A component that isn't set is 0, or null for an
     * object.
     *
     * @return a new builder
     */
    public static CameraConfigBuilder builder() {
      return new CameraConfigBuilder();
    }

    /**
     * Builds a {@link CameraConfig}. Each method sets the component of the same name and returns
     * the builder. (This is written out rather than generated by Lombok's @Builder: the Eclipse
     * compiler that VS Code uses generates invalid bytecode for Lombok's constructors at Java 25,
     * which crashes the robot program when it is simulated from VS Code.)
     */
    public static final class CameraConfigBuilder {
      private Transform3d robotToCameraTransform;
      private Pose3d poseForRobotToCameraTransformCalibration;
      private String id;
      private String location;
      private int width;
      private int height;
      private int autoExposure;
      private int exposure;
      private double gain;
      private double denoise;
      private double stdDevFactor;
      private double cameraBalanceRed;
      private double cameraBalanceBlue;

      private CameraConfigBuilder() {}

      public CameraConfigBuilder robotToCameraTransform(Transform3d robotToCameraTransform) {
        this.robotToCameraTransform = robotToCameraTransform;
        return this;
      }

      public CameraConfigBuilder poseForRobotToCameraTransformCalibration(
          Pose3d poseForRobotToCameraTransformCalibration) {
        this.poseForRobotToCameraTransformCalibration = poseForRobotToCameraTransformCalibration;
        return this;
      }

      public CameraConfigBuilder id(String id) {
        this.id = id;
        return this;
      }

      public CameraConfigBuilder location(String location) {
        this.location = location;
        return this;
      }

      public CameraConfigBuilder width(int width) {
        this.width = width;
        return this;
      }

      public CameraConfigBuilder height(int height) {
        this.height = height;
        return this;
      }

      public CameraConfigBuilder autoExposure(int autoExposure) {
        this.autoExposure = autoExposure;
        return this;
      }

      public CameraConfigBuilder exposure(int exposure) {
        this.exposure = exposure;
        return this;
      }

      public CameraConfigBuilder gain(double gain) {
        this.gain = gain;
        return this;
      }

      public CameraConfigBuilder denoise(double denoise) {
        this.denoise = denoise;
        return this;
      }

      public CameraConfigBuilder stdDevFactor(double stdDevFactor) {
        this.stdDevFactor = stdDevFactor;
        return this;
      }

      public CameraConfigBuilder cameraBalanceRed(double cameraBalanceRed) {
        this.cameraBalanceRed = cameraBalanceRed;
        return this;
      }

      public CameraConfigBuilder cameraBalanceBlue(double cameraBalanceBlue) {
        this.cameraBalanceBlue = cameraBalanceBlue;
        return this;
      }

      public CameraConfig build() {
        return new CameraConfig(
            robotToCameraTransform,
            poseForRobotToCameraTransformCalibration,
            id,
            location,
            width,
            height,
            autoExposure,
            exposure,
            gain,
            denoise,
            stdDevFactor,
            cameraBalanceRed,
            cameraBalanceBlue);
      }
    }
  }
}
