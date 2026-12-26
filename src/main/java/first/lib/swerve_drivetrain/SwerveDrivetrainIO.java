package first.lib.swerve_drivetrain;

import com.ctre.phoenix6.Utils;
import first.lib.swerve_drivetrain.SwerveDrivetrainConstants.SysIDCharacterizationMode;
import java.util.Optional;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.Force;

@java.lang.SuppressWarnings({"java:S1104"})
@GenerateBlank
public interface SwerveDrivetrainIO {
  @AutoLog
  public static class SwerveIOInputs {
    public boolean driveEnabled = false;
    public double driveStatorCurrent = 0.0;
    public double driveSupplyCurrent = 0.0;
    public double driveTemp = 0.0;
    public double driveVoltage = 0.0;
    public double driveWheelRotations = 0.0;

    public double steerAbsolutePositionRot = 0.0;

    public boolean steerEnabled = false;
    public double steerStatorCurrent = 0.0;
    public double steerSupplyCurrent = 0.0;
    public double steerTemp = 0.0;

    public double[] odometryDrivePositionsMeters = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  /** Contains all of the input data received from hardware. */
  @AutoLog
  public static class SwerveDrivetrainIOInputs {
    ChassisVelocities referenceChassisVelocities = new ChassisVelocities();
    ChassisVelocities measuredChassisVelocities = new ChassisVelocities();

    SwerveModulePosition[] swerveModulePositions = {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
    SwerveModuleVelocity[] swerveReferenceVelocities = {
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity()
    };
    SwerveModuleVelocity[] swerveMeasuredVelocities = {
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity(),
      new SwerveModuleVelocity()
    };

    double averageDriveCurrent = 0.0;
    // the drive motors' supply current limits in use
    double driveSupplyLimitAmps = 0.0;
    double driveSupplyLowerLimitAmps = 0.0;
    double driveSupplyLowerTimeSecs = 0.0;
    // the gyro's heading used for odometry (CTRE's RawHeading), wrapped to [-180, 180] degrees
    // since WPILib 2027's Rotation2d wraps its angle
    double rawHeadingDeg = 0.0;
    // the gyro's yaw, which is continuous: it isn't wrapped and keeps increasing (or decreasing)
    // past a full turn
    double yawDeg = 0.0;
    double pitchDeg = 0.0;
    double rollDeg = 0.0;
    // acceleration measured by the gyro, which includes gravity
    double xAccelG = 0.0;
    double yAccelG = 0.0;
    double zAccelG = 0.0;
    // components of the gyro's estimate of the gravity vector (unit vector, i.e., 1 g)
    double xGravityG = 0.0;
    double yGravityG = 0.0;
    double zGravityG = 0.0;
    // acceleration measured by the gyro less gravity (i.e., the acceleration of the robot)
    double xLinearAccelG = 0.0;
    double yLinearAccelG = 0.0;
    double zLinearAccelG = 0.0;
    boolean gyroConnected = false;

    // acceleration measured by SystemCore's onboard IMU along its own axes, which includes gravity,
    // for comparing with the gyro's when measuring impacts. WPILib documents these in m/s², but
    // AdvantageKit labels the same values (/SystemStats/IMU/AccelRaw) in g; the drivetrain's use of
    // them doesn't depend on which.
    double systemCoreAccelX = 0.0;
    double systemCoreAccelY = 0.0;
    double systemCoreAccelZ = 0.0;

    Pose2d customPose = new Pose2d();

    double odometryPeriod;
    int successfulDAQs;
    int failedDAQs;

    /**
     * Incremented whenever the odometry queues were full and the oldest sample had to be evicted. A
     * non-zero value means a loop overrun exceeded the queues' buffering capacity.
     */
    int droppedOdometrySamples;

    double[] odometryTimestamps = new double[] {};
    double[] odometryCTRETimestamps = new double[] {};
    Rotation2d[] odometryYawPositions = new Rotation2d[] {};
    // the gyro's continuous yaw at each odometry sample, for detecting jumps in the gyro's yaw and
    // measuring its angular velocity; odometry uses odometryYawPositions
    double[] odometryContinuousYawDeg = new double[] {};

    Rotation2d averageSwerveReferenceAngle = new Rotation2d();
    Rotation2d averageSwerveMeasuredAngle = new Rotation2d();
    double averageSwerveMeasuredSpeed = 0.0;
    double averageSwerveReferenceSpeed = 0.0;
  }

  public static class SwerveDrivetrainIOInputsCollection {
    SwerveIOInputsAutoLogged[] swerve = {
      new SwerveIOInputsAutoLogged(),
      new SwerveIOInputsAutoLogged(),
      new SwerveIOInputsAutoLogged(),
      new SwerveIOInputsAutoLogged()
    }; // FL, FR, BL, BR

    SwerveDrivetrainIOInputsAutoLogged drivetrain = new SwerveDrivetrainIOInputsAutoLogged();
  }

  /** Updates the set of loggable inputs. */
  public void updateInputs(SwerveDrivetrainIOInputsCollection inputs);

  /**
   * Sets the swerve modules in the x-stance orientation. In this orientation the wheels are aligned
   * to make an 'X'. This prevents the robot from rolling on an inclined surface and makes it more
   * difficult for other robots to push the robot, which is useful when shooting.
   */
  public void holdXStance();

  /**
   * Controls the drivetrain to move the robot with the desired velocities in the x, y, and
   * rotational directions. The velocities are specified from the field's frame of reference. They
   * are in WPILib's field coordinate system (from 2027, the origin is the center of the field, and
   * the positive x axis points toward the blue alliance wall). Zero degrees is aligned to the
   * positive x axis and increases in the CCW direction.
   *
   * @param xVelocity the desired velocity in the x direction
   * @param yVelocity the desired velocity in the y direction
   * @param rotationalVelocity the desired rotational velocity
   * @param isOpenLoop true for open-loop control; false for closed-loop control
   */
  public void driveFieldRelative(
      double xVelocityMPS,
      double yVelocityMPS,
      double rotationalVelocityRadiansPerSecond,
      boolean isOpenLoop);

  /**
   * Controls the drivetrain to move the robot with the desired velocities in the x and y
   * directions, while maintaining the specified rotation. The velocities are specified from the
   * field's frame of reference. They are in WPILib's field coordinate system (from 2027, the origin
   * is the center of the field, and the positive x axis points toward the blue alliance wall). Zero
   * degrees is aligned to the positive x axis and increases in the CCW direction.
   *
   * @param xVelocity the desired velocity in the x direction
   * @param yVelocity the desired velocity in the y direction
   * @param targetDirection the desired direction the robot should face
   * @param isOpenLoop true for open-loop control; false for closed-loop control
   */
  public void driveFieldRelativeFacingAngle(
      double xVelocityMPS, double yVelocityMPS, Rotation2d targetDirection, boolean isOpenLoop);

  /**
   * Sets the swerve modules wheels to point in the specified direction. The direction is specified
   * from the field's frame of reference. They are in WPILib's field coordinate system (from 2027,
   * the origin is the center of the field, and the positive x axis points toward the blue alliance
   * wall). Zero degrees is aligned to the positive x axis and increases in the CCW direction.
   *
   * @param targetDirection the desired direction each swerve module wheel should face
   */
  public void pointWheelsAt(Rotation2d targetDirection);

  /**
   * Controls the drivetrain to move the robot with the desired velocities in the x, y, and
   * rotational directions. The velocities are specified from the robot's frame of reference. In the
   * robot frame of reference, The origin of the robot is always the center of the robot. The
   * positive x direction is forward; the positive y direction, left. Zero degrees is aligned to the
   * positive x axis and increases in the CCW direction.
   *
   * @param xVelocity the desired velocity in the x direction
   * @param yVelocity the desired velocity in the y direction
   * @param rotationalVelocity the desired rotational velocity
   * @param isOpenLoop true for open-loop control; false for closed-loop control
   */
  public void driveRobotRelative(
      double xVelocityMPS,
      double yVelocityMPS,
      double rotationalVelocityRadiansPerSecond,
      boolean isOpenLoop);

  /**
   * Controls the drivetrain to move the robot with the desired velocities in the x, y, and
   * rotational directions. The velocities are specified from the robot's frame of reference. In the
   * robot frame of reference, The origin of the robot is always the center of the robot. The
   * positive x direction is forward; the positive y direction, left. Zero degrees is aligned to the
   * positive x axis and increases in the CCW direction.
   *
   * @param velocities the desired chassis velocities
   * @param isOpenLoop true for open-loop control; false for closed-loop control
   */
  public void applyRobotSpeeds(ChassisVelocities velocities, boolean isOpenLoop);

  /**
   * Controls the drivetrain to move the robot with the desired velocities in the x, y, and
   * rotational directions. The velocities are specified from the robot's frame of reference. In the
   * robot frame of reference, The origin of the robot is always the center of the robot. The
   * positive x direction is forward; the positive y direction, left. Zero degrees is aligned to the
   * positive x axis and increases in the CCW direction.
   *
   * @param speeds the desired chassis speeds
   * @param forcesX the robot-centric wheel forces in the x direction
   * @param forcesY the robot-centric wheel forces in the y direction
   * @param isOpenLoop true for open-loop control; false for closed-loop control
   */
  public void applyRobotSpeeds(
      ChassisVelocities velocities, Force[] forcesX, Force[] forcesY, boolean isOpenLoop);

  public void setDriveCurrent(double currentAmps);

  /**
   * Applies the specified characterization mode to the drivetrain with the specified value. This is
   * used to characterize the robot for the purpose of system identification.
   *
   * @param mode the specified characterization mode
   * @param value the value to apply to the characterization mode
   */
  public void applySysIdCharacterization(SysIDCharacterizationMode mode, double value);

  /**
   * Sets the robot's center of rotation. The origin is at the center of the robot. The positive x
   * direction is forward; the positive y direction, left.
   *
   * @param centerOfRotation the center of rotation of the robot (in units of meters)
   */
  public void setCenterOfRotation(Translation2d centerOfRotation);

  /**
   * Sets the brake mode of the drivetrain.
   *
   * @param enableDrive true to enable brake mode for drive motors; false to disable
   * @param enableSteer true to enable brake mode for steer motors; false to disable
   */
  public void setBrakeMode(boolean enableDrive, boolean enableSteer);

  /**
   * Sets the custom odometry of the robot to the specified pose. This method should only be invoked
   * when the rotation of the robot is known (e.g., at the start of an autonomous path). The pose is
   * in WPILib's field coordinate system (from 2027, the origin is the center of the field, and the
   * positive x axis points toward the blue alliance wall). Zero degrees is aligned to the positive
   * x axis and increases in the CCW direction.
   *
   * @param pose the specified pose to which is set the odometry
   */
  public void resetPose(Pose2d pose);

  /**
   * Return the custom pose at a given timestamp, if the buffer is not empty.
   *
   * @param timestampSeconds The pose's timestamp. Note that you must use a timestamp with an epoch
   *     since system startup (i.e., the epoch of this timestamp is the same epoch as {@link
   *     Utils#getCurrentTimeSeconds}). This means that you should use {@link
   *     Utils#getCurrentTimeSeconds} as your time source in this case. An FPGA timestamp can be
   *     converted to the correct timebase using {@link Utils#fpgaToCurrentTime}.
   * @return The pose at the given timestamp (or Optional.empty() if the buffer is empty).
   */
  // the only default method: @GenerateBlank requires every abstract method to return void, and the
  // generated SwerveDrivetrainIOBlank inherits this
  public default Optional<Pose2d> samplePoseAt(double timestamp) {
    return Optional.empty();
  }

  /**
   * Adds a vision measurement to the Kalman Filter for the custom pose estimator. This will correct
   * the odometry pose estimate while still accounting for measurement noise.
   *
   * @param visionRobotPoseMeters The pose of the robot as measured by the vision camera.
   * @param timestampSeconds The timestamp of the vision measurement in seconds. Note that you must
   *     use a timestamp with an epoch since system startup (i.e., the epoch of this timestamp is
   *     the same epoch as {@link Utils#getCurrentTimeSeconds}). This means that you should use
   *     {@link Utils#getCurrentTimeSeconds} as your time source or sync the epochs. An FPGA
   *     timestamp can be converted to the correct timebase using {@link Utils#fpgaToCurrentTime}.
   * @param visionMeasurementStdDevs Standard deviations of the vision pose measurement (x position
   *     in meters, y position in meters, and heading in radians). Increase these numbers to trust
   *     the vision pose measurement less.
   */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs);
}
