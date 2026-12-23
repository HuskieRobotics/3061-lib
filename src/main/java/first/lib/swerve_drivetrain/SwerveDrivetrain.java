// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.lib.swerve_drivetrain;

import static first.lib.swerve_drivetrain.SwerveDrivetrainConstants.*;
import static first.robot.Constants.*;
import static org.wpilib.units.Units.*;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.DriveFeedforwards;
import first.lib.RobotConfig;
import first.lib.leds.LEDs;
import first.lib.subsystem.FaultReporter;
import first.lib.swerve_drivetrain.SwerveDrivetrainConstants.SysIDCharacterizationMode;
import first.lib.util.CustomPoseEstimator;
import first.lib.util.FieldConstants;
import first.lib.util.LoggedTracer;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.MathUtils;
import first.lib.util.RobotOdometry;
import first.lib.util.SwerveRobotOdometry;
import first.lib.util.SysIdRoutineChooser;
import first.robot.Constants;
import first.robot.Field2d;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.util.Alert;

/**
 * This subsystem models the robot's drivetrain mechanism. It consists of a four swerve modules in
 * the MK4 family, each with two TalonFX motors and a CANcoder. It also consists of a Pigeon which
 * is used to measure the robot's rotation. While other hardware configurations are possible, and
 * 3061-lib supports hardware abstraction via the standard AdvantageKit architecture, 3061-lib only
 * supports CTRE devices at this time.
 */
public class SwerveDrivetrain extends SubsystemBase implements CustomPoseEstimator {

  private final SwerveDrivetrainIO io;
  private final SwerveDrivetrainIO.SwerveDrivetrainIOInputsCollection inputs =
      new SwerveDrivetrainIO.SwerveDrivetrainIOInputsCollection();

  /*
   * If TUNING is set to true in Constants.java, the following tunables will be available in
   * AdvantageScope. This enables efficient tuning of PID coefficients without restarting the code.
   */

  private final LoggedTunableNumber testingMode =
      new LoggedTunableNumber("Drivetrain/TestingMode", 0);
  private final LoggedTunableNumber driveCurrent =
      new LoggedTunableNumber("Drivetrain/DriveCurrent", 0);
  private final LoggedTunableNumber driveVelocity =
      new LoggedTunableNumber("Drivetrain/DriveVelocity", 0);

  private final LoggedTunableNumber autoDriveKp =
      new LoggedTunableNumber("AutoDrive/DriveKp", RobotConfig.getInstance().getAutoDriveKP());
  private final LoggedTunableNumber autoDriveKi =
      new LoggedTunableNumber("AutoDrive/DriveKi", RobotConfig.getInstance().getAutoDriveKI());
  private final LoggedTunableNumber autoDriveKd =
      new LoggedTunableNumber("AutoDrive/DriveKd", RobotConfig.getInstance().getAutoDriveKD());
  private final LoggedTunableNumber autoTurnKp =
      new LoggedTunableNumber("AutoDrive/TurnKp", RobotConfig.getInstance().getAutoTurnKP());
  private final LoggedTunableNumber autoTurnKi =
      new LoggedTunableNumber("AutoDrive/TurnKi", RobotConfig.getInstance().getAutoTurnKI());
  private final LoggedTunableNumber autoTurnKd =
      new LoggedTunableNumber("AutoDrive/TurnKd", RobotConfig.getInstance().getAutoTurnKD());
  private final LoggedTunableNumber autoCrossTrackKp =
      new LoggedTunableNumber(
          "AutoDrive/CrossTrackKp", RobotConfig.getInstance().getAutoCrossTrackKP());

  private final LoggedTunableNumber slowModeMultiplierTuneable =
      new LoggedTunableNumber(
          "Drivetrain/SlowModeMultiplier", RobotConfig.getInstance().getRobotSlowModeMultiplier());
  private final LoggedTunableNumber maxAccelerationWhenLimitedTuneable =
      new LoggedTunableNumber(
          "Drivetrain/MaxAccelerationWhenLimitedMPSPS",
          RobotConfig.getInstance().getRobotMaxAccelerationWhenLimitedMPSPS());
  private final LoggedTunableNumber maxAngularAccelerationWhenLimitedTuneable =
      new LoggedTunableNumber(
          "Drivetrain/MaxAngularAccelerationWhenLimitedRPSPS",
          RobotConfig.getInstance().getRobotMaxAngularAccelerationWhenLimitedRPSPS());

  private final PIDController autoXController =
      new PIDController(autoDriveKp.get(), autoDriveKi.get(), autoDriveKd.get());
  private final PIDController autoYController =
      new PIDController(autoDriveKp.get(), autoDriveKi.get(), autoDriveKd.get());
  private final PIDController autoThetaController =
      new PIDController(autoTurnKp.get(), autoTurnKi.get(), autoTurnKd.get());
  private final PIDController autoCrossTrackController =
      new PIDController(
          autoCrossTrackKp.get(),
          RobotConfig.getInstance().getAutoCrossTrackKI(),
          RobotConfig.getInstance().getAutoCrossTrackKD());

  private FollowPathV2.Builder pathBuilder;

  private boolean isFieldRelative = true;
  private boolean isTranslationSlowMode = false;
  private boolean isRotationSlowMode = false;
  private double slowModeMultiplier = RobotConfig.getInstance().getRobotSlowModeMultiplier();

  // set to true upon construction to trigger disabling break mode shortly after the code starts
  private boolean brakeMode = true;
  private Timer brakeModeTimer = new Timer();
  private static final double BREAK_MODE_DELAY_SEC = 10.0;

  private SlewRateLimiter xFilter =
      new SlewRateLimiter(RobotConfig.getInstance().getRobotMaxAccelerationWhenLimitedMPSPS());
  private SlewRateLimiter yFilter =
      new SlewRateLimiter(RobotConfig.getInstance().getRobotMaxAccelerationWhenLimitedMPSPS());
  private SlewRateLimiter thetaFilter =
      new SlewRateLimiter(
          RobotConfig.getInstance().getRobotMaxAngularAccelerationWhenLimitedRPSPS());

  private boolean accelerationLimiting = false;
  private boolean driveToPoseCanceled = false;
  private static final double ACCELERATION_LIMITING_MAX_VELOCITY_MPS = 1.5;
  private static final double ACCELERATION_LIMITING_MAX_ANGULAR_VELOCITY_RPS = 4.0;

  private Alert noPoseAlert =
      new Alert(
          "NoPoseFromVision",
          "Attempted to reset pose from vision, but no pose was found.",
          Alert.Level.MEDIUM);
  private Alert pathFileMissingAlert =
      new Alert(
          "swerve auto path not found",
          "Could not find the specified path file.",
          Alert.Level.HIGH);

  private final SwerveRobotOdometry odometry;
  private int constrainPoseToFieldCount = 0;

  /*
   * State for validating odometry samples. When a CAN bus drops out, Phoenix continues to invoke
   * the telemetry callback with a valid timestamp but with every signal at its default value of
   * zero. Integrating those zeros produces an enormous, bogus twist. Refer to isOdometrySampleValid.
   */
  private int previousSuccessfulDAQs = -1;
  private double lastAcceptedOdometryTimestamp = -1.0;
  // the gyro's continuous yaw at the last accepted sample; refer to getOdometryYawDeltaDeg
  private double lastAcceptedOdometryContinuousYawDeg = 0.0;
  // the gyro's heading at the last accepted sample, as given to the pose estimator
  private Rotation2d lastAcceptedOdometryYaw = new Rotation2d();
  private int rejectedOdometrySampleCount = 0;
  private int skidCorrectedSampleCount = 0;
  // the distance the robot has driven since the robot code started, which only increases, so that
  // the distance driven in a match is the increase over the match
  private double distanceMeters = 0.0;
  // the robot's angular velocity measured by the gyro in the last iteration; refer to
  // computeGyroAngularVelocity
  private double gyroAngularVelocityRadPerSec = 0.0;

  // the robot-relative velocity the modules reported in the previous iteration, for calculating the
  // robot's acceleration; refer to logAccelerationDisagreement
  private double lastVelocityTimestamp = -1.0;
  private double lastVxMPS = 0.0;
  private double lastVyMPS = 0.0;
  private static final double METERS_PER_SECOND_SQUARED_PER_G =
      Gs.of(1.0).in(MetersPerSecondPerSecond);

  /*
   * Impacts; refer to logImpacts. The drivetrain can accelerate the robot horizontally only as hard
   * as the lesser of the wheels' grip and the drive motors' force allow. SDS's MK5 spike grip tread
   * grips carpet with a coefficient of friction of about 2.25 (Spectrum 3847's tilt-table test), so
   * the motors are the limit: at the 60 A slip current (SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT),
   * four Kraken X60s at the MK5n R2 ratio accelerate Savanna (62 kg) at about 0.94 g. So more than
   * IMPACT_THRESHOLD_G must come from outside the robot: a collision, a wall, or a field element. If
   * the slip current is raised past about 96 A, the drivetrain alone could reach the threshold.
   * An impact ends when the acceleration falls below IMPACT_END_G, which keeps a single, ringing
   * impact from being counted more than once.
   */
  private static final double IMPACT_THRESHOLD_G = 1.5;
  private static final double IMPACT_END_G = 1.0;
  // the Pigeon 2 reports each axis of acceleration from -2 g to just under 2 g
  private static final double PIGEON_ACCELEROMETER_LIMIT_G = 1.999;
  private static final ImpactLogKeys PIGEON_IMPACT_LOG_KEYS = ImpactLogKeys.forSensor("Pigeon");
  private static final ImpactLogKeys SYSTEM_CORE_IMPACT_LOG_KEYS =
      ImpactLogKeys.forSensor("SystemCoreIMU");
  private final ImpactDetector pigeonImpactDetector =
      new ImpactDetector(IMPACT_THRESHOLD_G, IMPACT_END_G);
  // SystemCore's onboard IMU measures impacts too, to compare with the Pigeon's
  private final HorizontalAccelerationEstimator systemCoreHorizontalAcceleration =
      new HorizontalAccelerationEstimator();
  private final ImpactDetector systemCoreImpactDetector =
      new ImpactDetector(IMPACT_THRESHOLD_G, IMPACT_END_G);

  /*
   * The module positions most recently given to the pose estimator. While the robot is skidding
   * these diverge from the raw measurements in modulePositions, so the estimator's baseline has to
   * be tracked separately. Refer to removeSkid.
   */
  private SwerveModulePosition[] integratedModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };

  // the location of each module relative to the center of the robot, for calculating the component
  // of each module's motion that is due to the robot rotating; refer to getRotationalComponents
  private final Translation2d[] moduleLocations =
      RobotConfig.getInstance().getSwerveModulePositions();

  private final Alert odometryUnhealthyAlert =
      new Alert(
          "odometryUnhealthy",
          "Rejecting odometry samples; check the CAN bus and the gyro connection.",
          Alert.Level.HIGH);
  private final Alert poseFarOutsideFieldAlert =
      new Alert(
          "poseFarOutsideField",
          "Estimated pose is far outside of the field; relying on vision to recover.",
          Alert.Level.MEDIUM);

  private Pose2d customPose = new Pose2d();

  private double[] initialDistance = {0.0, 0.0, 0.0, 0.0};

  private boolean isRotationOverrideEnabled = false;

  private SwerveModulePosition[] modulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };

  /**
   * SysId routine for characterizing translation. This is used to find FF/PID gains for the drive
   * motors. This should be used when the drive motors are using voltage control.
   */
  private final SysIdRoutine sysIdRoutineTranslationVolts =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, // Use default ramp rate (1 V/s)
              Volts.of(4), // Reduce dynamic step voltage to 4 V to prevent brownout
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output ->
                  applySysIdCharacterization(
                      SysIDCharacterizationMode.TRANSLATION_VOLTS, output.in(Volts)),
              null,
              this));

  /**
   * SysId routine for characterizing translation. This is used to find FF/PID gains for the drive
   * motors. This should be used when the drive motors are using TorqueCurrentFOC control.
   */
  private final SysIdRoutine sysIdRoutineTranslationCurrent =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(10).per(Second), // Use ramp rate of 5 A/s
              Volts.of(20), // Use dynamic step of 10 A
              Seconds.of(5), // Use timeout of 5 seconds
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output ->
                  applySysIdCharacterization(
                      SysIDCharacterizationMode.TRANSLATION_CURRENT,
                      output.in(Volts)), // treat volts as amps
              null,
              this));

  /**
   * SysId routine for characterizing steer. This is used to find FF/PID gains for the steer motors.
   * This should be used when the steer motors are using voltage control.
   */
  private final SysIdRoutine sysIdRoutineSteerVolts =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, // Use default ramp rate (1 V/s)
              Volts.of(7), // Use dynamic voltage of 7 V
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              volts ->
                  applySysIdCharacterization(
                      SysIDCharacterizationMode.STEER_VOLTS, volts.in(Volts)),
              null,
              this));

  /**
   * SysId routine for characterizing steer. This is used to find FF/PID gains for the steer motors.
   * This should be used when the steer motors are using TorqueCurrentFOC control.
   */
  private final SysIdRoutine sysIdRoutineSteerCurrent =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(10).per(Second), // Use ramp rate of 5 A/s
              Volts.of(20), // Use dynamic step of 10 A
              Seconds.of(5), // Use timeout of 5 seconds
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output ->
                  applySysIdCharacterization(
                      SysIDCharacterizationMode.STEER_CURRENT,
                      output.in(Volts)), // treat volts as amps
              null,
              this));

  /*
   * SysId routine for characterizing rotation.
   * This is used to find PID gains for the FieldCentricFacingAngle HeadingController.
   * See the documentation of SwerveRequest.SysIdSwerveRotation for info on importing the log to SysId.
   */
  private final SysIdRoutine sysIdRoutineRotation =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              /* This is in radians per second², but SysId only supports "volts per second" */
              Volts.of(Math.PI / 6).per(Second),
              /* This is in radians per second, but SysId only supports "volts" */
              Volts.of(Math.PI),
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> {
                /* output is actually radians per second, but SysId only supports "volts" */
                applySysIdCharacterization(
                    SysIDCharacterizationMode.ROTATION_VOLTS, output.in(Volts));
                /* also log the requested output for SysId */
                SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
              },
              null,
              this));

  /**
   * Creates a new Drivetrain subsystem.
   *
   * @param io the abstracted interface for the drivetrain
   */
  public SwerveDrivetrain(SwerveDrivetrainIO io) {
    this.io = io;

    this.autoThetaController.enableContinuousInput(-Math.PI, Math.PI);

    AutoBuilder.configure(
        this::getPose, // Robot pose supplier
        this::resetPose, // Method to reset odometry (will be called if your auto has a starting
        // pose)
        this::getRobotRelativeVelocities, // ChassisVelocities supplier. MUST BE ROBOT RELATIVE
        this::applyRobotVelocitiesWithFeedForwards, // Method that will drive the robot given ROBOT
        // RELATIVE ChassisVelocities
        new PPHolonomicDriveController( // HolonomicPathFollowerConfig, this should likely live in
            // your Constants class
            new com.pathplanner.lib.config.PIDConstants(
                RobotConfig.getInstance().getAutoDriveKP(),
                RobotConfig.getInstance().getAutoDriveKI(),
                RobotConfig.getInstance().getAutoDriveKD()), // Translation PID constants
            new com.pathplanner.lib.config.PIDConstants(
                RobotConfig.getInstance().getAutoTurnKP(),
                RobotConfig.getInstance().getAutoTurnKI(),
                RobotConfig.getInstance().getAutoTurnKD())), // Rotation PID constants
        RobotConfig.getInstance().getPathPlannerRobotConfig(),
        this::shouldFlipAutoPath,
        this // Reference to this subsystem to set requirements
        );

    // BLine uses progress-based (formerly t-ratio-based) translation handoffs, which are configured
    // by the default_handoff_mode in deploy/autos/config.json rather than here
    this.pathBuilder =
        new FollowPathV2.Builder(
                DriveType.SWERVE,
                this,
                this::getPose,
                this::resetPose,
                this::getRobotRelativeVelocities,
                this::applyRobotVelocities,
                autoXController, // for translation
                autoThetaController, // for rotation
                autoCrossTrackController) // for cross-track
            .withDefaultShouldFlip();

    this.odometry = new SwerveRobotOdometry();
    RobotOdometry.setInstance(this.odometry);
    this.odometry.setCustomEstimator(this);

    this.xFilter.reset(0.0);
    this.yFilter.reset(0.0);
    this.thetaFilter.reset(0.0);

    SysIdRoutineChooser.getInstance().addOption("Translation Volts", sysIdRoutineTranslationVolts);

    SysIdRoutineChooser.getInstance()
        .addOption("Translation Current", sysIdRoutineTranslationCurrent);

    SysIdRoutineChooser.getInstance().addOption("Steer Volts", sysIdRoutineSteerVolts);

    SysIdRoutineChooser.getInstance().addOption("Steer Current", sysIdRoutineSteerCurrent);

    SysIdRoutineChooser.getInstance().addOption("Rotation Volts", sysIdRoutineRotation);
  }

  /**
   * Returns the robot-relative velocities of the robot.
   *
   * @return the robot-relative velocities of the robot
   */
  public ChassisVelocities getRobotRelativeVelocities() {
    return this.inputs.drivetrain.measuredChassisVelocities;
  }

  /**
   * Applies the specified robot-relative velocities to the drivetrain along with the specified feed
   * forward forces.
   *
   * @param chassisVelocities the robot-relative velocities of the robot
   * @param feedforwards the feed forward forces to apply
   */
  public void applyRobotVelocities(ChassisVelocities chassisVelocities) {

    // always calculate whenever we are driving so that we maintain a history of recent values
    this.xFilter.calculate(chassisVelocities.vx);
    this.yFilter.calculate(chassisVelocities.vy);
    this.thetaFilter.calculate(chassisVelocities.omega);

    this.io.applyRobotSpeeds(chassisVelocities, false);
  }

  /**
   * Applies the specified robot-relative velocities to the drivetrain along with the specified feed
   * forward forces.
   *
   * @param chassisVelocities the robot-relative velocities of the robot
   * @param feedforwards the feed forward forces to apply
   */
  public void applyRobotVelocitiesWithFeedForwards(
      ChassisVelocities chassisVelocities, DriveFeedforwards feedforwards) {

    // always calculate whenever we are driving so that we maintain a history of recent values
    this.xFilter.calculate(chassisVelocities.vx);
    this.yFilter.calculate(chassisVelocities.vy);
    this.thetaFilter.calculate(chassisVelocities.omega);

    this.io.applyRobotSpeeds(
        chassisVelocities,
        feedforwards.robotRelativeForcesX(),
        feedforwards.robotRelativeForcesY(),
        false);
  }

  public void pointWheelsAt(Rotation2d angle) {
    // always calculate whenever we are driving so that we maintain a history of recent values
    this.xFilter.calculate(0.0);
    this.yFilter.calculate(0.0);
    this.thetaFilter.calculate(0.0);

    this.io.pointWheelsAt(angle);
  }

  /**
   * Zeroes the gyroscope. This sets the current rotation of the robot to zero degrees. This method
   * is intended to be invoked only when the alignment between the robot's rotation and the gyro is
   * sufficiently different to make field-relative driving difficult. The robot needs to be
   * positioned facing away from the driver, ideally aligned to a field wall before this method is
   * invoked.
   */
  public void zeroGyroscope() {
    Pose2d pose = this.getPose();
    Pose2d zeroedPose = new Pose2d(pose.getX(), pose.getY(), new Rotation2d());

    // the pose estimator's baseline is the integrated module positions; refer to resetPose
    this.odometry.resetPose(
        Rotation2d.fromRadians(Units.degreesToRadians(this.inputs.drivetrain.rawHeadingDeg)),
        this.integratedModulePositions,
        zeroedPose);
  }

  public FollowPathV2.Builder getPathBuilder() {
    return this.pathBuilder;
  }

  /**
   * Returns the rotation of the robot. Zero degrees is facing away from the driver station; CCW is
   * positive.
   *
   * @return the rotation of the robot
   */
  public Rotation2d getRotation() {
    return this.odometry.getEstimatedPose().getRotation();
  }

  /**
   * Returns the yaw of the drivetrain as reported by the gyro in degrees. Unlike {@link
   * #getRotation()} and the raw heading used for odometry, this angle is continuous: it isn't
   * wrapped to [-180, 180] degrees, so it keeps increasing (or decreasing) past a full turn as the
   * robot rotates (e.g., two counterclockwise turns from zero is 720 degrees). This makes it
   * suitable for counting rotations or detecting a jump in the gyro's yaw (e.g., a gyro that drops
   * off the CAN bus and reports zero). It is the gyro's yaw, not the robot's field-relative
   * rotation; usually, the getRotation method should be invoked instead.
   *
   * <p>WPILib 2027's Rotation2d wraps its angle to [-180, 180] degrees; so, construct a Rotation2d
   * from this value only when the wrapping doesn't matter.
   *
   * @return the continuous yaw of the drivetrain as reported by the gyro in degrees
   */
  public double getYawDeg() {
    return this.inputs.drivetrain.yawDeg;
  }

  /**
   * Sets the rotation of the robot to the specified value. This method should only be invoked when
   * the rotation of the robot is known (e.g., at the start of an autonomous path). Usually, the
   * resetPose method is used instead. Zero degrees is facing away from the driver station; CCW is
   * positive.
   *
   * @param expectedYaw the rotation of the robot (in degrees)
   */
  public void setGyroOffset(Angle expectedYaw) {
    this.resetPose(
        new Pose2d(
            this.odometry.getEstimatedPose().getTranslation(),
            Rotation2d.fromRadians(expectedYaw.in(Radians))));
  }

  /**
   * Returns the pose of the robot (e.g., x and y position of the robot on the field and the robot's
   * rotation). The origin of the field is always the blue origin (i.e., the positive x-axis points
   * away from the blue alliance wall). Zero degrees is aligned to the positive x axis and increases
   * in the CCW direction.
   *
   * @return the pose of the robot
   */
  public Pose2d getPose() {
    return this.odometry.getEstimatedPose();
  }

  /**
   * Returns the pose of the robot as determined by the wheels and the gyro alone, without any
   * vision measurements. In simulation, the wheels never slip, so this is the robot's true pose,
   * which simulated cameras use to generate their observations. On the robot, comparing it to
   * {@link #getPose()} shows how much vision is correcting odometry.
   *
   * @return the pose of the robot as determined by the wheels and the gyro alone
   */
  public Pose2d getOdometryPose() {
    return this.odometry.getOdometryPose();
  }

  /**
   * Sets the odometry of the robot to the specified pose. This method should only be invoked when
   * the rotation of the robot is known (e.g., at the start of an autonomous path). The origin of
   * the field is always the blue origin (i.e., the positive x-axis points away from the blue
   * alliance wall). Zero degrees is aligned to the positive x axis and increases in the CCW
   * direction.
   *
   * @param pose the specified pose to which is set the odometry
   */
  public void resetPose(Pose2d pose) {
    // Reset the pose estimator with the integrated module positions rather than the raw ones. The
    // estimator computes each module's delta relative to the positions it was last given, and every
    // odometry update gives it the integrated positions, which diverge from the raw ones while the
    // robot skids (and whenever a module drives backwards; refer to integrateOdometrySample).
    this.odometry.resetPose(
        Rotation2d.fromDegrees(this.inputs.drivetrain.rawHeadingDeg),
        this.integratedModulePositions,
        pose);
  }

  /**
   * Sets the odometry of the robot based on the supplied pose (e.g., from the vision subsystem).
   * The robot can be positioned in front of an AprilTag and this method can be invoked to reset the
   * robot's pose based on tag.
   *
   * @param poseSupplier the supplier of the pose to which set the robot's odometry
   */
  public void resetPoseToVision(Supplier<Pose3d> poseSupplier) {
    Pose3d pose = poseSupplier.get();
    if (pose != null) {
      noPoseAlert.set(false);
      this.resetPose(pose.toPose2d());
    } else {
      noPoseAlert.set(true);
    }
  }

  /**
   * Controls the drivetrain to move the robot with the desired velocities in the x, y, and
   * rotational directions. The velocities may be specified from either the robot's frame of
   * reference or the field's frame of reference. In the robot's frame of reference, the positive x
   * direction is forward; the positive y direction, left; position rotation, CCW. In the field
   * frame of reference, the positive x direction is away from the blue alliance wall and the
   * positive y direction is to a blue alliance driver's left. This method accounts for the fact
   * that the origin of the field is always the corner to the right of the blue alliance driver
   * station. A positive rotational velocity always rotates the robot in the CCW direction.
   *
   * <p>If the translation or rotation slow mode features are enabled, the corresponding velocities
   * will be scaled to enable finer control.
   *
   * <p>If the drive mode is X, the robot will ignore the specified velocities and turn the swerve
   * modules into the x-stance orientation.
   *
   * @param xVelocityMPS the desired velocity in the x direction (m/s)
   * @param yVelocityMPS the desired velocity in the y direction (m/s)
   * @param rotationalVelocityRadiansPerSecond the desired rotational velocity (rad/s)
   * @param isOpenLoop true for open-loop control; false for closed-loop control
   * @param isFieldRelative true to for field-relative motion; false, for robot-relative
   */
  public void drive(
      double xVelocityMPS,
      double yVelocityMPS,
      double rotationalVelocityRadiansPerSecond,
      boolean isOpenLoop,
      boolean isFieldRelative) {

    // log velocity before and after filter
    Logger.recordOutput(SUBSYSTEM_NAME + "/requestedXVelocity", xVelocityMPS);
    Logger.recordOutput(SUBSYSTEM_NAME + "/requestedYVelocity", yVelocityMPS);
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/requestedRotationalVelocity", rotationalVelocityRadiansPerSecond);

    // always calculate whenever we are driving so that we maintain a history of recent values
    this.xFilter.calculate(xVelocityMPS);
    this.yFilter.calculate(yVelocityMPS);
    this.thetaFilter.calculate(rotationalVelocityRadiansPerSecond);

    // log velocity after filter
    Logger.recordOutput(SUBSYSTEM_NAME + "/filteredXVelocity", this.xFilter.lastValue());
    Logger.recordOutput(SUBSYSTEM_NAME + "/filteredYVelocity", this.yFilter.lastValue());
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/filteredRotationalVelocity", this.thetaFilter.lastValue());

    if (accelerationLimiting) {
      xVelocityMPS = this.xFilter.lastValue();
      yVelocityMPS = this.yFilter.lastValue();
      rotationalVelocityRadiansPerSecond = this.thetaFilter.lastValue();
      double currentVelocity = Math.sqrt(Math.pow(xVelocityMPS, 2) + Math.pow(yVelocityMPS, 2));
      if (currentVelocity > ACCELERATION_LIMITING_MAX_VELOCITY_MPS) {
        xVelocityMPS = xVelocityMPS / currentVelocity * ACCELERATION_LIMITING_MAX_VELOCITY_MPS;
        yVelocityMPS = yVelocityMPS / currentVelocity * ACCELERATION_LIMITING_MAX_VELOCITY_MPS;
      }

      if (rotationalVelocityRadiansPerSecond > ACCELERATION_LIMITING_MAX_ANGULAR_VELOCITY_RPS) {
        rotationalVelocityRadiansPerSecond = ACCELERATION_LIMITING_MAX_ANGULAR_VELOCITY_RPS;
      } else if (rotationalVelocityRadiansPerSecond
          < -ACCELERATION_LIMITING_MAX_ANGULAR_VELOCITY_RPS) {
        rotationalVelocityRadiansPerSecond = -ACCELERATION_LIMITING_MAX_ANGULAR_VELOCITY_RPS;
      }
    }

    // if translation or rotation is in slow mode, multiply the x and y velocities by the
    // slow-mode multiplier
    if (isTranslationSlowMode) {
      xVelocityMPS = xVelocityMPS * slowModeMultiplier;
      yVelocityMPS = yVelocityMPS * slowModeMultiplier;
    }

    if (Constants.DEMO_MODE) {
      double velocity = Math.sqrt(Math.pow(xVelocityMPS, 2) + Math.pow(yVelocityMPS, 2));

      if (velocity > DEMO_MODE_MAX_VELOCITY_MPS) {
        double scale = DEMO_MODE_MAX_VELOCITY_MPS / velocity;
        xVelocityMPS = xVelocityMPS * scale;
        yVelocityMPS = yVelocityMPS * scale;
      }
    }

    // if rotation is in slow mode, multiply the rotational velocity by the slow-mode multiplier
    if (isRotationSlowMode) {
      rotationalVelocityRadiansPerSecond = rotationalVelocityRadiansPerSecond * slowModeMultiplier;
    }

    if (isFieldRelative) {
      // the origin of the field is always the corner to the right of the blue alliance driver
      // station. As a result, "forward" from a field-relative perspective when on the red
      // alliance, is in the negative x direction. Similarly, "left" from a field-relative
      // perspective when on the red alliance is in the negative y direction.
      if (Field2d.getInstance().getAlliance() != Alliance.BLUE) {
        xVelocityMPS = xVelocityMPS * -1;
        yVelocityMPS = yVelocityMPS * -1;
      }
      this.io.driveFieldRelative(
          xVelocityMPS, yVelocityMPS, rotationalVelocityRadiansPerSecond, isOpenLoop);
    } else {
      this.io.driveRobotRelative(
          xVelocityMPS, yVelocityMPS, rotationalVelocityRadiansPerSecond, isOpenLoop);
    }
  }

  /**
   * Controls the drivetrain to move the robot with the desired velocities in the x and y
   * directions, while keeping the robot aligned to the specified target rotation. The velocities
   * must be specified from the field's frame of reference as field relative mode is assumed. In the
   * field frame of reference, the origin of the field is always the blue origin (i.e., the positive
   * x-axis points away from the blue alliance wall). Zero degrees is aligned to the positive x axis
   * and increases in the CCW direction.
   *
   * <p>If the translation slow mode feature is enabled, the corresponding velocities will be scaled
   * to enable finer control.
   *
   * @param xVelocityMPS the desired velocity in the x direction (m/s)
   * @param yVelocityMPS the desired velocity in the y direction (m/s)
   * @param targetDirection the desired direction of the robot's orientation. Zero degrees is
   *     aligned to the positive x axis and increases in the CCW direction.
   * @param isOpenLoop true for open-loop control; false for closed-loop control
   */
  public void driveFacingAngle(
      double xVelocityMPS, double yVelocityMPS, Rotation2d targetDirection, boolean isOpenLoop) {

    // always calculate whenever we are driving so that we maintain a history of recent values
    this.xFilter.calculate(xVelocityMPS);
    this.yFilter.calculate(yVelocityMPS);
    this.thetaFilter.calculate(0.0);

    // if translation or rotation is in slow mode, multiply the x and y velocities by the
    // slow-mode multiplier
    if (isTranslationSlowMode) {
      xVelocityMPS = xVelocityMPS * slowModeMultiplier;
      yVelocityMPS = yVelocityMPS * slowModeMultiplier;
    }

    if (Constants.DEMO_MODE) {
      double velocity = Math.sqrt(Math.pow(xVelocityMPS, 2) + Math.pow(yVelocityMPS, 2));
      if (velocity > DEMO_MODE_MAX_VELOCITY_MPS) {
        double scale = DEMO_MODE_MAX_VELOCITY_MPS / velocity;
        xVelocityMPS = xVelocityMPS * scale;
        yVelocityMPS = yVelocityMPS * scale;
      }
    }

    if (Field2d.getInstance().getAlliance() != Alliance.BLUE) {
      xVelocityMPS = xVelocityMPS * -1;
      yVelocityMPS = yVelocityMPS * -1;
    }
    this.io.driveFieldRelativeFacingAngle(xVelocityMPS, yVelocityMPS, targetDirection, isOpenLoop);

    Logger.recordOutput(SUBSYSTEM_NAME + "/DriveFacingAngle/targetDirection", targetDirection);
  }

  /**
   * Stops the motion of the robot. Since the motors are in brake mode, the robot will stop soon
   * after this method is invoked.
   */
  public void stop() {
    this.io.driveRobotRelative(0.0, 0.0, 0.0, false);
  }

  /**
   * Puts the drivetrain into the x-stance orientation. In this orientation the wheels are aligned
   * to make an 'X'. This prevents the robot from rolling on an inclined surface and makes it more
   * difficult for other robots to push the robot, which is useful when shooting.
   */
  public void holdXstance() {
    this.io.holdXStance();
  }

  /**
   * This method is invoked each iteration of the scheduler. The primarily responsibility is to
   * update the drivetrain inputs from the hardware-specific layer. In addition, the odometry of the
   * robot, brake mode, and controllers are updated.
   */
  @Override
  public void periodic() {

    if (testingMode.get() == 1) {
      if (driveCurrent.get() != 0) {
        this.io.setDriveCurrent(driveCurrent.get());
      } else if (driveVelocity.get() != 0) {
        this.drive(driveVelocity.get(), 0.0, 0.0, false, true);
      }
    }

    this.io.updateInputs(this.inputs);
    Logger.processInputs(SUBSYSTEM_NAME, this.inputs.drivetrain);
    Logger.processInputs(SUBSYSTEM_NAME + "/FL", this.inputs.swerve[0]);
    Logger.processInputs(SUBSYSTEM_NAME + "/FR", this.inputs.swerve[1]);
    Logger.processInputs(SUBSYSTEM_NAME + "/BL", this.inputs.swerve[2]);
    Logger.processInputs(SUBSYSTEM_NAME + "/BR", this.inputs.swerve[3]);

    // update odometry
    this.updateOdometry();
    this.logAccelerationDisagreement();
    this.logImpacts();

    // give chassis speeds to odometry for public access throughout the robot
    this.odometry.updateChassisVelocities(this.getRobotRelativeVelocities());

    // custom pose vs default pose
    Pose2d pose = this.odometry.getEstimatedPose();
    this.customPose = this.inputs.drivetrain.customPose;
    Logger.recordOutput(SUBSYSTEM_NAME + "/Pose", pose);
    Logger.recordOutput(SUBSYSTEM_NAME + "/CustomPose", this.customPose);
    Logger.recordOutput(SUBSYSTEM_NAME + "/OdometryPose", this.odometry.getOdometryPose());

    // check for position outside the field due to slipping
    this.constrainPoseToField(pose);

    Logger.recordOutput(SUBSYSTEM_NAME + "/FieldRelative", this.getFieldRelative());

    // the robot's speed as a plain number, so that its mean and maximum per match can be measured
    // from the log without decoding the chassis velocities struct
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/SpeedMPS",
        Math.hypot(
            inputs.drivetrain.measuredChassisVelocities.vx,
            inputs.drivetrain.measuredChassisVelocities.vy));

    if (ENABLE_EXTRA_LOGGING) {
      Logger.recordOutput(
          SUBSYSTEM_NAME + "/FRPose",
          pose.transformBy(
              new Transform2d(
                  RobotConfig.getInstance().getFrontRightCornerPosition(), new Rotation2d())));
    }

    // update the brake mode based on the robot's velocity and state (enabled/disabled)
    updateBrakeMode();

    // update tunables
    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          autoXController.setPID(pid[0], pid[1], pid[2]);
          autoYController.setPID(pid[0], pid[1], pid[2]);
        },
        autoDriveKp,
        autoDriveKi,
        autoDriveKd);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> autoThetaController.setPID(pid[0], pid[1], pid[2]),
        autoTurnKp,
        autoTurnKi,
        autoTurnKd);
    LoggedTunableNumber.ifChanged(
        hashCode(), pid -> autoCrossTrackController.setP(pid[0]), autoCrossTrackKp);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        limits -> {
          slowModeMultiplier = limits[0];
        },
        slowModeMultiplierTuneable);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        limits -> {
          xFilter = new SlewRateLimiter(limits[0]);
          yFilter = new SlewRateLimiter(limits[0]);
          thetaFilter = new SlewRateLimiter(limits[1]);
        },
        maxAccelerationWhenLimitedTuneable,
        maxAngularAccelerationWhenLimitedTuneable);

    Logger.recordOutput(SUBSYSTEM_NAME + "/SlowModeMultiplier", slowModeMultiplier);
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/MaxAccelerationWhenLimited", maxAccelerationWhenLimitedTuneable.get());
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/MaxAngularAccelerationWhenLimited",
        maxAngularAccelerationWhenLimitedTuneable.get());

    // Record cycle time
    LoggedTracer.record("Drivetrain");
  }

  /**
   * Logs how much the acceleration the gyro's accelerometer measures (#185) disagrees with the
   * acceleration the wheels report. The two disagree when the wheels don't reflect how the robot is
   * moving: in a collision, when the robot is pushed sideways to its wheels, or when all four
   * wheels slip together, none of which the skid ratio can detect. Nothing acts on these yet; they
   * are logged so that a threshold for detecting collisions can be chosen from data (refer to
   * #116).
   *
   * <p>The wheels' acceleration is calculated from successive snapshots of the robot-relative
   * velocity the modules report. An accelerometer on a turning robot measures more than the change
   * in that velocity: the robot's frame rotates, so a robot driving forward while turning left
   * accelerates to its left. So, the acceleration is the change in the robot-relative velocity plus
   * omega cross v: (dvx/dt - omega * vy, dvy/dt + omega * vx).
   *
   * <p>This assumes that the gyro's x and y axes are the robot's, which depends on the gyro's mount
   * pose, and that the gyro is near the robot's center. A gyro away from the center also measures
   * the acceleration of turning about the center, which shows as disagreement while the robot
   * spins. The two also differ in timing: the module velocities are a snapshot from the end of the
   * odometry samples, and the gyro's acceleration is its most recent update.
   */
  private void logAccelerationDisagreement() {
    double[] timestamps = this.inputs.drivetrain.odometryTimestamps;
    if (timestamps.length == 0) {
      return;
    }
    double timestamp = timestamps[timestamps.length - 1];
    double dt = timestamp - this.lastVelocityTimestamp;
    if (this.lastVelocityTimestamp >= 0.0 && dt <= 0.0) {
      return;
    }

    ChassisVelocities velocities = this.inputs.drivetrain.measuredChassisVelocities;
    boolean havePrevious = this.lastVelocityTimestamp >= 0.0;
    double lastVx = this.lastVxMPS;
    double lastVy = this.lastVyMPS;
    this.lastVelocityTimestamp = timestamp;
    this.lastVxMPS = velocities.vx;
    this.lastVyMPS = velocities.vy;
    if (!havePrevious) {
      return;
    }

    double omega = this.gyroAngularVelocityRadPerSec;
    Translation2d wheel =
        new Translation2d(
            (velocities.vx - lastVx) / dt - omega * velocities.vy,
            (velocities.vy - lastVy) / dt + omega * velocities.vx);
    Translation2d gyro =
        new Translation2d(
                this.inputs.drivetrain.xLinearAccelG, this.inputs.drivetrain.yLinearAccelG)
            .times(METERS_PER_SECOND_SQUARED_PER_G);

    // the disagreement is measured from real logs after matches (e.g., by log-analyzer), so it is
    // always logged; the accelerations themselves can be recomputed by replaying a log with extra
    // logging enabled
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/Collision/AccelerationDisagreementMPS2", gyro.minus(wheel).getNorm());
    if (ENABLE_EXTRA_LOGGING) {
      Logger.recordOutput(SUBSYSTEM_NAME + "/Collision/WheelAccelerationMPS2", wheel);
      Logger.recordOutput(SUBSYSTEM_NAME + "/Collision/GyroAccelerationMPS2", gyro);
      Logger.recordOutput(
          SUBSYSTEM_NAME + "/Collision/GyroAccelerationG",
          gyro.getNorm() / METERS_PER_SECOND_SQUARED_PER_G);
    }
  }

  /**
   * Counts impacts and logs how hard each one was, so that the forces on the robot can be compared
   * from match to match and season to season, and related to the failures that follow them. An
   * impact is horizontal acceleration that the drivetrain couldn't have produced on its own; refer
   * to IMPACT_THRESHOLD_G.
   *
   * <p>Two sensors measure impacts, until testing shows which is better: the Pigeon, and
   * SystemCore's onboard IMU. Each one's entries are under Collision/Pigeon/ or
   * Collision/SystemCoreIMU/:
   *
   * <ul>
   *   <li>HorizontalAccelG: the robot's horizontal acceleration.
   *   <li>ImpactCount: the number of impacts since the robot code started, which only increases.
   *   <li>ImpactPeakG: 0, except in the iteration in which an impact ends, when it is the largest
   *       horizontal acceleration measured during that impact. The number of impacts harder than
   *       any threshold is then the number of times this rises above it.
   * </ul>
   *
   * <p>Also:
   *
   * <ul>
   *   <li>Collision/Pigeon/AccelerometerSaturated: true while any axis of the Pigeon's
   *       accelerometer is at the limit of its range (2 g). The robot's acceleration is then at
   *       least what was measured, but how much more is unknown, so the peak of an impact that
   *       saturates the accelerometer is only a lower bound. SystemCore's IMU's range isn't
   *       documented, so it has no such entry.
   *   <li>Collision/SystemCoreIMU/OneG: the size of 1 g in the units SystemCore's IMU reports, as
   *       measured while the robot was disabled: about 9.81 if it reports m/s², or about 1 if it
   *       reports g. Refer to HorizontalAccelerationEstimator, which takes the vertical direction
   *       from the same readings, since SystemCore's mounting isn't known either.
   * </ul>
   *
   * <p>Each sensor's acceleration is read once per iteration, while an impact may last only a few
   * hundredths of a second. So, the peaks are the largest accelerations sampled during an impact,
   * which may be less than the actual peaks.
   */
  private void logImpacts() {
    double pigeonG =
        Math.hypot(this.inputs.drivetrain.xLinearAccelG, this.inputs.drivetrain.yLinearAccelG);
    this.logImpacts(PIGEON_IMPACT_LOG_KEYS, pigeonG, this.pigeonImpactDetector);
    boolean saturated =
        Math.abs(this.inputs.drivetrain.xAccelG) >= PIGEON_ACCELEROMETER_LIMIT_G
            || Math.abs(this.inputs.drivetrain.yAccelG) >= PIGEON_ACCELEROMETER_LIMIT_G
            || Math.abs(this.inputs.drivetrain.zAccelG) >= PIGEON_ACCELEROMETER_LIMIT_G;
    Logger.recordOutput(SUBSYSTEM_NAME + "/Collision/Pigeon/AccelerometerSaturated", saturated);

    double systemCoreG =
        this.systemCoreHorizontalAcceleration.update(
            this.inputs.drivetrain.systemCoreAccelX,
            this.inputs.drivetrain.systemCoreAccelY,
            this.inputs.drivetrain.systemCoreAccelZ,
            RobotBase.isEnabled());
    this.logImpacts(SYSTEM_CORE_IMPACT_LOG_KEYS, systemCoreG, this.systemCoreImpactDetector);
    Logger.recordOutput(
        SUBSYSTEM_NAME + "/Collision/SystemCoreIMU/OneG",
        this.systemCoreHorizontalAcceleration.getOneG());
  }

  /**
   * Detects impacts in one sensor's horizontal acceleration and logs them; refer to logImpacts().
   *
   * @param keys the keys under which the sensor's impacts are logged
   * @param horizontalG the robot's horizontal acceleration measured by the sensor (g)
   * @param impactDetector the sensor's impact detector
   */
  private void logImpacts(ImpactLogKeys keys, double horizontalG, ImpactDetector impactDetector) {
    double endedImpactPeakG = impactDetector.update(horizontalG);
    Logger.recordOutput(keys.horizontalAccelG(), horizontalG);
    Logger.recordOutput(keys.impactCount(), impactDetector.getCount());
    Logger.recordOutput(keys.impactPeakG(), endedImpactPeakG);
  }

  /**
   * The keys under which one sensor's impacts are logged. They are built once rather than
   * concatenated every iteration, which would create new strings for the garbage collector to clean
   * up.
   *
   * @param horizontalAccelG the key for the sensor's horizontal acceleration
   * @param impactCount the key for the number of impacts that the sensor has detected
   * @param impactPeakG the key for the peak acceleration of the impact that just ended
   */
  private record ImpactLogKeys(String horizontalAccelG, String impactCount, String impactPeakG) {
    /**
     * Returns the keys for the specified sensor.
     *
     * @param sensor the sensor's name, used in its entries' names
     * @return the keys for the sensor
     */
    static ImpactLogKeys forSensor(String sensor) {
      String prefix = SUBSYSTEM_NAME + "/Collision/" + sensor + "/";
      return new ImpactLogKeys(
          prefix + "HorizontalAccelG", prefix + "ImpactCount", prefix + "ImpactPeakG");
    }
  }

  /**
   * Replays the odometry samples that were captured by the hardware-specific layer since the last
   * iteration into the pose estimator. Samples that can't be trusted are rejected instead of being
   * integrated, and the wheel distances are corrected while the robot is skidding.
   *
   * <p>When a CAN bus drops out (as happened when the 2026 robot's CANivore browned out and
   * re-enumerated on USB), Phoenix continues to publish a SwerveDriveState with a valid timestamp
   * but with every signal at its default value of zero. Integrating a sample in which all four
   * wheel distances and the gyro's yaw simultaneously jump to zero yields a twist of tens of
   * meters, which teleports the estimated pose off of the field.
   */
  private void updateOdometry() {
    // The queues in the hardware-specific layer are drained together, so these arrays are expected
    // to be the same length. Bail out rather than risk an exception if that ever changes. The
    // continuous yaw isn't included because older logs don't have it; refer to
    // getOdometryYawDeltaDeg.
    int sampleCount =
        Math.min(
            inputs.drivetrain.odometryTimestamps.length,
            inputs.drivetrain.odometryYawPositions.length);
    for (int moduleIndex = 0; moduleIndex < this.modulePositions.length; moduleIndex++) {
      sampleCount =
          Math.min(
              sampleCount,
              Math.min(
                  inputs.swerve[moduleIndex].odometryDrivePositionsMeters.length,
                  inputs.swerve[moduleIndex].odometryTurnPositions.length));
    }

    // The gyro and data acquisition counters describe the state of the bus at the end of this
    // iteration, whereas the queued samples span the entire iteration. Samples that were captured
    // before the bus failed are still valid, so these signals only raise an alert for the driver;
    // they must not gate the samples themselves. Each sample is validated individually instead.
    boolean daqAdvanced = inputs.drivetrain.successfulDAQs != this.previousSuccessfulDAQs;
    this.previousSuccessfulDAQs = inputs.drivetrain.successfulDAQs;
    this.odometryUnhealthyAlert.set(
        !inputs.drivetrain.gyroConnected || (sampleCount > 0 && !daqAdvanced));

    // The skid ratio is derived from inputs.drivetrain.swerveMeasuredVelocities, which is a single
    // snapshot of the module velocities taken once per iteration, so it is the same for every
    // sample drained below.
    this.gyroAngularVelocityRadPerSec = this.computeGyroAngularVelocity(sampleCount);
    boolean skidding =
        this.computeSkidRatio(this.gyroAngularVelocityRadPerSec) >= SKID_RATIO_THRESHOLD;

    for (int i = 0; i < sampleCount; i++) {
      if (!isOdometrySampleValid(i)) {
        // Do not commit this sample to modulePositions. The displacement of each module is computed
        // relative to the last accepted sample, so skipping a sample makes the next accepted
        // sample's displacement span the gap. No distance is lost; it is only deferred.
        this.rejectedOdometrySampleCount++;
        continue;
      }

      this.integrateOdometrySample(i, skidding);
    }

    Logger.recordOutput(
        SUBSYSTEM_NAME + "/SkidCorrectedSampleCount", this.skidCorrectedSampleCount);

    Logger.recordOutput(
        SUBSYSTEM_NAME + "/RejectedOdometrySampleCount", this.rejectedOdometrySampleCount);

    Logger.recordOutput(SUBSYSTEM_NAME + "/DistanceMeters", this.distanceMeters);
  }

  /**
   * Returns the change in the gyro's yaw from the last accepted odometry sample to the specified
   * sample.
   *
   * <p>This uses the gyro's continuous yaw rather than the headings in odometryYawPositions.
   * Rotation2d wraps its angle to [-180, 180] degrees, and so does the difference between two of
   * them. A wrapped difference hides a jump of a whole number of turns: a gyro that drops off the
   * bus reports a yaw of zero, and in the log that motivated isOdometrySampleValid the robot's yaw
   * was 720.21 degrees, whose wrapped difference from zero is 0.21 degrees and would have been
   * accepted at any threshold. A wrapped difference also aliases any interval in which the robot
   * turned more than half a revolution, such as one that spans a run of rejected samples.
   *
   * <p>Logs recorded before the continuous yaw was added to the odometry samples don't include it.
   * When replaying one of those, this falls back to the wrapped difference between the headings,
   * which still detects a jump unless the robot is near a whole number of turns.
   *
   * @param sampleIndex the index of the sample
   * @return the change in the gyro's yaw, in degrees, since the last accepted sample
   */
  private double getOdometryYawDeltaDeg(int sampleIndex) {
    if (sampleIndex < inputs.drivetrain.odometryContinuousYawDeg.length) {
      return inputs.drivetrain.odometryContinuousYawDeg[sampleIndex]
          - this.lastAcceptedOdometryContinuousYawDeg;
    }
    Rotation2d yaw = inputs.drivetrain.odometryYawPositions[sampleIndex];
    return yaw.minus(this.lastAcceptedOdometryYaw).getDegrees();
  }

  /**
   * Returns the robot's angular velocity, as measured by the gyro, over the interval from the last
   * accepted odometry sample to the newest sample drained in this iteration.
   *
   * <p>This is derived from the queued yaw samples rather than from a separate angular velocity
   * signal so that it shares a timebase with the odometry samples it is used to correct.
   *
   * @param sampleCount the number of odometry samples drained in this iteration
   * @return the angular velocity in radians per second, or 0.0 if there is no interval to measure
   */
  private double computeGyroAngularVelocity(int sampleCount) {
    if (sampleCount == 0 || this.lastAcceptedOdometryTimestamp < 0.0) {
      return 0.0;
    }

    double elapsedTime =
        inputs.drivetrain.odometryTimestamps[sampleCount - 1] - this.lastAcceptedOdometryTimestamp;
    if (elapsedTime <= 0.0) {
      return 0.0;
    }

    return Units.degreesToRadians(this.getOdometryYawDeltaDeg(sampleCount - 1)) / elapsedTime;
  }

  /**
   * Returns the ratio between the translational speed of the fastest module and that of the
   * slowest, after the rotational component of each module's velocity has been removed. A robot
   * that is tracking cleanly has all four modules translating at the same speed, giving a ratio of
   * 1.0; a wheel that is slipping spins faster than the rest and drives the ratio up. Refer to
   * https://www.pramit.gg/post/is-my-robot-skidding for details.
   *
   * <p>The rotational component is derived from the gyro rather than from the modules. A robot
   * pinned against a field element typically breaks traction on one side while the other side
   * grips, and inverse kinematics attributes that left-to-right difference to rotation. Removing
   * that phantom rotation evens out the translational speeds and hides the skid. In a log of the
   * robot being driven into the hub, the right modules spun at 3 m/s while the left modules and the
   * gyro were nearly still, yet the module-derived rotation held the ratio near 2.2.
   *
   * @param omegaRadiansPerSecond the robot's angular velocity as measured by the gyro
   * @return the skid ratio, or 1.0 if the robot is not translating enough to compute one
   */
  private double computeSkidRatio(double omegaRadiansPerSecond) {
    Translation2d[] rotational = this.getRotationalComponents(omegaRadiansPerSecond);

    double maxTranslation = 0.0;
    double minTranslation = Double.POSITIVE_INFINITY;
    for (int moduleIndex = 0; moduleIndex < this.modulePositions.length; moduleIndex++) {
      Translation2d measured =
          new Translation2d(
              inputs.drivetrain.swerveMeasuredVelocities[moduleIndex].velocity,
              inputs.drivetrain.swerveMeasuredVelocities[moduleIndex].angle);
      double translation = measured.minus(rotational[moduleIndex]).getNorm();
      maxTranslation = Math.max(translation, maxTranslation);
      minTranslation = Math.min(translation, minTranslation);
    }

    if (ENABLE_EXTRA_LOGGING) {
      Logger.recordOutput(SUBSYSTEM_NAME + "/maxTranslation", maxTranslation);
      Logger.recordOutput(SUBSYSTEM_NAME + "/minTranslation", minTranslation);
    }

    double skidRatio = 1.0;
    // Only calculate the skid ratio if the robot is translating fast enough for it to mean
    // something; near a standstill, sensor noise alone produces ratios in the hundreds. The slowest
    // module's speed is floored rather than required to be nonzero, because a module that is not
    // moving at all while another is moving -- one gripping while the rest spin -- is the strongest
    // indication of skid there is.
    if (maxTranslation > SKID_RATIO_MIN_TRANSLATION_MPS) {
      skidRatio = maxTranslation / Math.max(minTranslation, 1e-4);
    }
    Logger.recordOutput(SUBSYSTEM_NAME + "/skidRatio", skidRatio);

    return skidRatio;
  }

  /**
   * Returns the component of each module's motion that is due only to the robot rotating about its
   * center: the module's location rotated 90 degrees counterclockwise and scaled by the rotation.
   * This is the rotational term of the swerve inverse kinematics, and, because it is linear, it
   * works for displacements as well as velocities: given an angular velocity in radians per second,
   * it returns each module's rotational velocity in meters per second; given a change in heading in
   * radians, each module's rotational displacement in meters.
   *
   * <p>This is computed directly rather than with SwerveDriveKinematics, which RobotConfig
   * constructs anew each time it is requested and which would return each component as a speed and
   * a Rotation2d only for it to be converted back to a vector.
   *
   * @param rotation the angular velocity, in radians per second, or the change in heading, in
   *     radians
   * @return the rotational component of each module's velocity or displacement
   */
  private Translation2d[] getRotationalComponents(double rotation) {
    Translation2d[] rotational = new Translation2d[this.moduleLocations.length];
    for (int moduleIndex = 0; moduleIndex < this.moduleLocations.length; moduleIndex++) {
      rotational[moduleIndex] =
          new Translation2d(
              -rotation * this.moduleLocations[moduleIndex].getY(),
              rotation * this.moduleLocations[moduleIndex].getX());
    }
    return rotational;
  }

  /**
   * Integrates one validated odometry sample into the pose estimator and advances the baselines
   * that subsequent samples are measured against.
   *
   * @param sampleIndex the index of the sample to integrate
   * @param skidding true if the modules are slipping and the wheel distances should be corrected
   *     before they are integrated
   */
  private void integrateOdometrySample(int sampleIndex, boolean skidding) {
    boolean firstSample = this.lastAcceptedOdometryTimestamp < 0.0;

    if (firstSample) {
      // There is no previous sample to take a displacement against, so seed both baselines.
      for (int moduleIndex = 0; moduleIndex < this.modulePositions.length; moduleIndex++) {
        this.integratedModulePositions[moduleIndex].distance =
            inputs.swerve[moduleIndex].odometryDrivePositionsMeters[sampleIndex];
        this.integratedModulePositions[moduleIndex].angle =
            inputs.swerve[moduleIndex].odometryTurnPositions[sampleIndex];
      }
    } else {
      // The displacement of each module since the last accepted sample, as a vector in the robot
      // frame: how far the wheel rolled, in the direction the wheel was pointing.
      Translation2d[] displacements = new Translation2d[this.modulePositions.length];
      for (int moduleIndex = 0; moduleIndex < this.modulePositions.length; moduleIndex++) {
        displacements[moduleIndex] =
            new Translation2d(
                inputs.swerve[moduleIndex].odometryDrivePositionsMeters[sampleIndex]
                    - this.modulePositions[moduleIndex].distance,
                inputs.swerve[moduleIndex].odometryTurnPositions[sampleIndex]);
      }

      if (skidding) {
        displacements =
            this.removeSkid(
                displacements, Units.degreesToRadians(this.getOdometryYawDeltaDeg(sampleIndex)));
        this.skidCorrectedSampleCount++;
      }

      // SwerveDriveKinematics.toTwist2d takes each module's delta as the scalar difference in
      // distance directed along the *end* angle, so storing the magnitude and the direction of the
      // desired displacement makes the estimator integrate exactly that vector. This turns
      // distance into an unsigned path length rather than a signed odometer, which is immaterial
      // because only the difference between consecutive samples is ever read. A module that didn't
      // move has no direction, so it keeps its previous angle.
      for (int moduleIndex = 0; moduleIndex < this.modulePositions.length; moduleIndex++) {
        this.integratedModulePositions[moduleIndex].distance +=
            displacements[moduleIndex].getNorm();
        this.integratedModulePositions[moduleIndex].angle =
            displacements[moduleIndex]
                .getAngle()
                .orElse(this.integratedModulePositions[moduleIndex].angle);
      }
    }

    for (int moduleIndex = 0; moduleIndex < this.modulePositions.length; moduleIndex++) {
      this.modulePositions[moduleIndex].distance =
          inputs.swerve[moduleIndex].odometryDrivePositionsMeters[sampleIndex];
      this.modulePositions[moduleIndex].angle =
          inputs.swerve[moduleIndex].odometryTurnPositions[sampleIndex];
    }

    this.lastAcceptedOdometryTimestamp = inputs.drivetrain.odometryTimestamps[sampleIndex];
    this.lastAcceptedOdometryYaw = inputs.drivetrain.odometryYawPositions[sampleIndex];
    if (sampleIndex < inputs.drivetrain.odometryContinuousYawDeg.length) {
      this.lastAcceptedOdometryContinuousYawDeg =
          inputs.drivetrain.odometryContinuousYawDeg[sampleIndex];
    }

    Translation2d previousTranslation = this.odometry.getOdometryPose().getTranslation();
    this.odometry.updateWithTime(
        inputs.drivetrain.odometryTimestamps[sampleIndex],
        inputs.drivetrain.odometryYawPositions[sampleIndex],
        this.integratedModulePositions);

    // Measure distance from the wheel-and-gyro odometry rather than the estimated pose, so that
    // vision corrections and pose resets don't count as driving. The first sample only seeds the
    // baselines, so any change in pose it causes isn't driving either.
    if (!firstSample) {
      this.distanceMeters +=
          this.odometry.getOdometryPose().getTranslation().getDistance(previousTranslation);
    }
  }

  /**
   * Replaces the measured module displacements with the displacements the modules would have had if
   * none of them were slipping.
   *
   * <p>Each module's displacement is the sum of a rotational component, which is fixed by the
   * change in heading and the module's location, and a translational component, which is common to
   * all four modules when the robot is tracking cleanly. A slipping wheel rolls farther than it
   * carries the chassis, so it inflates its own translational component; the smallest of the four
   * is the one least contaminated by slip. Attributing that one to every module discards the
   * slipped distance instead of integrating it.
   *
   * <p>Skipping the update entirely would not discard anything: the pose estimator's baseline only
   * advances when it is given a sample, so the next accepted sample's delta would span the skid and
   * reintroduce every slipped meter.
   *
   * <p>This recovers the true chassis displacement exactly as long as at least one wheel is not
   * slipping, and is a no-op when none of them are. It has two limitations. If all four wheels slip
   * together there is no clean reference and the correction can only partially help. And because it
   * assumes a bad wheel reports too much distance, a wheel that reports too little -- one that is
   * dragging, or whose encoder is miscalibrated -- becomes the reference and its deficit is spread
   * to the other three, which is worse than not correcting at all.
   *
   * <p>An alternative this method does not take is to use the second smallest translation as the
   * reference rather than the smallest. That would fix the under-reporting wheel, but it gives up
   * the case of three wheels slipping at once, which the smallest recovers exactly and the second
   * smallest degrades to worse than no correction.
   *
   * @param displacements the measured displacement of each module since the last accepted sample
   * @param dthetaRadians the change in the robot's heading over the same interval
   * @return the corrected displacement of each module
   */
  private Translation2d[] removeSkid(Translation2d[] displacements, double dthetaRadians) {
    Translation2d[] rotational = this.getRotationalComponents(dthetaRadians);

    Translation2d smallestTranslation = null;
    for (int moduleIndex = 0; moduleIndex < displacements.length; moduleIndex++) {
      Translation2d translational = displacements[moduleIndex].minus(rotational[moduleIndex]);
      if (smallestTranslation == null || translational.getNorm() < smallestTranslation.getNorm()) {
        smallestTranslation = translational;
      }
    }

    Translation2d[] corrected = new Translation2d[displacements.length];
    for (int moduleIndex = 0; moduleIndex < displacements.length; moduleIndex++) {
      corrected[moduleIndex] = smallestTranslation.plus(rotational[moduleIndex]);
    }
    return corrected;
  }

  /**
   * Returns true if the specified odometry sample is physically plausible given the last accepted
   * sample. A sample is rejected if any wheel or the gyro moved farther than the robot could have
   * moved in the elapsed time.
   *
   * @param sampleIndex the index of the sample to validate
   * @return true if the sample can be trusted
   */
  private boolean isOdometrySampleValid(int sampleIndex) {
    double timestamp = inputs.drivetrain.odometryTimestamps[sampleIndex];

    // Always accept the first sample; there is nothing to compare it against.
    if (this.lastAcceptedOdometryTimestamp < 0.0) {
      return true;
    }

    // A timestamp that does not advance falls back to the minimum tolerance rather than rejecting
    // the sample outright, so that a stalled timestamp cannot reject every subsequent sample.
    double elapsedTime = Math.max(0.0, timestamp - this.lastAcceptedOdometryTimestamp);

    double maxWheelDelta =
        Math.max(
            ODOMETRY_MIN_WHEEL_DELTA_METERS,
            RobotConfig.getInstance().getRobotMaxVelocityMPS()
                * ODOMETRY_MAX_DELTA_SCALAR
                * elapsedTime);

    for (int moduleIndex = 0; moduleIndex < this.modulePositions.length; moduleIndex++) {
      double wheelDelta =
          Math.abs(
              inputs.swerve[moduleIndex].odometryDrivePositionsMeters[sampleIndex]
                  - this.modulePositions[moduleIndex].distance);
      if (wheelDelta > maxWheelDelta) {
        return false;
      }
    }

    double maxYawDelta =
        Math.max(
            ODOMETRY_MIN_YAW_DELTA_DEG,
            Units.radiansToDegrees(RobotConfig.getInstance().getRobotMaxAngularVelocityRPS())
                * ODOMETRY_MAX_DELTA_SCALAR
                * elapsedTime);

    // the continuous yaw detects a gyro dropout at any heading; refer to getOdometryYawDeltaDeg
    double yawDelta = Math.abs(this.getOdometryYawDeltaDeg(sampleIndex));

    return yawDelta <= maxYawDelta;
  }

  /**
   * Constrains the estimated pose to the field if the robot has drifted slightly off of it due to
   * wheel slip.
   *
   * <p>The pose is the center of the robot, but it is the bumpers that meet the field's walls. So,
   * the entire robot, not just its center, is kept on the field: the center is kept at least half
   * of the robot's footprint, at its current heading, away from each wall. This assumes that the
   * bumpers are centered on the robot. A robot whose config doesn't specify its dimensions with
   * bumpers is treated as a point, which constrains only its center.
   *
   * <p>Only small excursions are corrected. A pose that is far off of the field is the result of
   * corrupt odometry rather than slip, and clamping it would pin the robot to a field corner and
   * discard an estimate that vision can still recover. Resetting the pose also clears the pose
   * estimator's buffered odometry samples and accumulated vision corrections, so the deadband keeps
   * this from resetting the pose on every iteration while the robot is pressed against a wall.
   *
   * @param pose the current estimated pose
   */
  private void constrainPoseToField(Pose2d pose) {
    // half of the extent of the robot's footprint along each of the field's axes; for a rectangle
    // rotated by theta, that's (length * |cos(theta)| + width * |sin(theta)|) / 2 along the x axis
    // and (length * |sin(theta)| + width * |cos(theta)|) / 2 along the y axis
    double halfLength = RobotConfig.getInstance().getRobotLengthWithBumpersMeters() / 2.0;
    double halfWidth = RobotConfig.getInstance().getRobotWidthWithBumpersMeters() / 2.0;
    double cos = Math.abs(pose.getRotation().getCos());
    double sin = Math.abs(pose.getRotation().getSin());
    double halfExtentX = halfLength * cos + halfWidth * sin;
    double halfExtentY = halfLength * sin + halfWidth * cos;

    double constrainedX =
        Math.clamp(pose.getX(), halfExtentX, FieldConstants.fieldLength - halfExtentX);
    double constrainedY =
        Math.clamp(pose.getY(), halfExtentY, FieldConstants.fieldWidth - halfExtentY);

    // how far the robot extends past the field's boundary
    double errorX = Math.abs(pose.getX() - constrainedX);
    double errorY = Math.abs(pose.getY() - constrainedY);
    double error = Math.max(errorX, errorY);

    boolean farOutsideField = error > CONSTRAIN_POSE_TO_FIELD_MAX_ERROR_METERS;
    this.poseFarOutsideFieldAlert.set(farOutsideField);

    if (error > CONSTRAIN_POSE_TO_FIELD_DEADBAND_METERS && !farOutsideField) {
      // Correct both axes with a single reset so that neither axis is computed from a stale pose.
      this.resetPose(new Pose2d(constrainedX, constrainedY, pose.getRotation()));
      this.constrainPoseToFieldCount++;
    }

    Logger.recordOutput(
        SUBSYSTEM_NAME + "/ConstrainPoseToFieldCount", this.constrainPoseToFieldCount);
    Logger.recordOutput(SUBSYSTEM_NAME + "/RobotOutsideFieldMeters", error);
  }

  /**
   * Returns true if field relative mode is enabled
   *
   * @return true if field relative mode is enabled
   */
  public boolean getFieldRelative() {
    return isFieldRelative;
  }

  /**
   * Enables field-relative mode. When enabled, the joystick inputs specify the velocity of the
   * robot in the frame of reference of the field.
   */
  public void enableFieldRelative() {
    this.isFieldRelative = true;
  }

  /**
   * Disables field-relative mode. When disabled, the joystick inputs specify the velocity of the
   * robot in the frame of reference of the robot.
   */
  public void disableFieldRelative() {
    this.isFieldRelative = false;
  }

  /**
   * Enables slow mode for translation. When enabled, the robot's translational velocities will be
   * scaled down.
   */
  public void enableTranslationSlowMode() {
    this.isTranslationSlowMode = true;
  }

  /**
   * Disables slow mode for translation. When disabled, the robot's translational velocities will
   * not be scaled.
   */
  public void disableTranslationSlowMode() {
    this.isTranslationSlowMode = false;
  }

  /**
   * Enables slow mode for rotation. When enabled, the robot's rotational velocity will be scaled
   * down.
   */
  public void enableRotationSlowMode() {
    this.isRotationSlowMode = true;
  }

  /**
   * Disables slow mode for rotation. When disabled, the robot's rotational velocity will not be
   * scaled.
   */
  public void disableRotationSlowMode() {
    this.isRotationSlowMode = false;
  }

  /**
   * Sets the robot's center of rotation. The origin is at the center of the robot. The positive x
   * direction is forward; the positive y direction, left.
   *
   * @param x the x coordinate of the robot's center of rotation (in meters)
   * @param y the y coordinate of the robot's center of rotation (in meters)
   */
  public void setCenterOfRotation(double x, double y) {
    io.setCenterOfRotation(new Translation2d(x, y));
  }

  /** Resets the robot's center of rotation to the center of the robot. */
  public void resetCenterOfRotation() {
    setCenterOfRotation(0.0, 0.0);
  }

  /**
   * Returns the average current of the swerve module drive motors in amps.
   *
   * @return the average current of the swerve module drive motors in amps
   */
  public double getAverageDriveCurrent() {
    return this.inputs.drivetrain.averageDriveCurrent;
  }

  /**
   * Get the position of all drive wheels in radians.
   *
   * @return the position of all drive wheels in radians
   */
  public double[] getWheelRadiusCharacterizationPosition() {
    double[] positions = new double[inputs.swerve.length];
    for (int i = 0; i < inputs.swerve.length; i++) {
      positions[i] =
          inputs.drivetrain.swerveModulePositions[i].distance
              / (RobotConfig.getInstance().getWheelRadiusMeters());
    }
    return positions;
  }

  /**
   * Captures the initial positions of the drive wheels. This method is intended to be invoked at
   * the start of an autonomous path to measure the distance traveled by the robot.
   */
  public void captureInitialConditions() {
    for (int i = 0; i < this.inputs.swerve.length; i++) {
      this.initialDistance[i] = inputs.drivetrain.swerveModulePositions[i].distance;
    }
  }

  /**
   * Returns true if the auto path, which is always defined for a blue alliance robot, should be
   * flipped to the red alliance side of the field.
   *
   * @return true if the auto path should be flipped to the red alliance side of the field
   */
  public boolean shouldFlipAutoPath() {
    return Field2d.getInstance().getAlliance() == Alliance.RED;
  }

  /**
   * If the robot is enabled and brake mode is not enabled, enable it. If the robot is disabled, has
   * stopped moving for the specified period of time, and brake mode is enabled; disable it.
   */
  private void updateBrakeMode() {
    if (RobotBase.isEnabled()) {
      if (!brakeMode) {
        brakeMode = true;
        setBrakeMode(true, true);
      }
      brakeModeTimer.restart();

    } else if (!RobotBase.isEnabled()) {
      boolean stillMoving = false;
      double velocityLimit = RobotConfig.getInstance().getRobotMaxCoastVelocityMPS();
      if (Math.abs(this.inputs.drivetrain.measuredChassisVelocities.vx) > velocityLimit
          || Math.abs(this.inputs.drivetrain.measuredChassisVelocities.vy) > velocityLimit) {
        stillMoving = true;
        brakeModeTimer.restart();
      }

      if (brakeMode && !stillMoving && brakeModeTimer.hasElapsed(BREAK_MODE_DELAY_SEC)) {
        brakeMode = false;
        setBrakeMode(false, false);
      }
    }
  }

  private void setBrakeMode(boolean enableDrive, boolean enableSteer) {
    this.io.setBrakeMode(enableDrive, enableSteer);
  }

  public void coastDriveWheels() {
    this.io.setBrakeMode(false, true);
  }

  public void enableRotationOverride() {
    this.isRotationOverrideEnabled = true;
  }

  public void disableRotationOverride() {
    this.isRotationOverrideEnabled = false;
  }

  /*
   * enable and disable acceleration limiting
   */
  public void enableAccelerationLimiting() {
    this.accelerationLimiting = true;
  }

  public void disableAccelerationLimiting() {
    this.accelerationLimiting = false;
  }

  public Optional<Rotation2d> getRotationTargetOverride() {
    // Some condition that should decide if we want to override rotation
    if (this.isRotationOverrideEnabled) {
      Rotation2d targetRotation = new Rotation2d();
      Logger.recordOutput(SUBSYSTEM_NAME + "/rotationOverride", targetRotation);
      return Optional.of(targetRotation);
    } else {
      // return an empty optional when we don't want to override the path's rotation
      return Optional.empty();
    }
  }

  public Pose2d getFutureRobotPose(
      double translationSecondsInFuture, double rotationSecondsInFuture) {
    // project the robot pose into the future based on the current translational velocity; don't
    // project the current rotational velocity as that will adversely affect the control loop
    // attempting to reach the rotational setpoint.
    return this.getPose()
        .plus(
            new Twist2d(
                    this.getRobotRelativeVelocities().vx * translationSecondsInFuture,
                    this.getRobotRelativeVelocities().vy * translationSecondsInFuture,
                    this.getRobotRelativeVelocities().omega * rotationSecondsInFuture)
                .exp());
  }

  public Pose2d getCustomEstimatedPose() {
    return this.customPose;
  }

  public void resetCustomPose(Pose2d poseMeters) {
    this.io.resetPose(poseMeters);
  }

  public Optional<Pose2d> samplePoseAt(double timestamp) {
    return this.io.samplePoseAt(timestamp);
  }

  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    this.io.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  private void applySysIdCharacterization(SysIDCharacterizationMode mode, double value) {
    this.io.applySysIdCharacterization(mode, value);
  }

  public Command getSystemCheckCommand() {
    return Commands.sequence(
            Commands.runOnce(this::disableFieldRelative, this),
            getSwerveCheckCommand(SwerveCheckTypes.LEFT),
            getSwerveCheckCommand(SwerveCheckTypes.RIGHT),
            getSwerveCheckCommand(SwerveCheckTypes.FORWARD),
            getSwerveCheckCommand(SwerveCheckTypes.BACKWARD),
            getSwerveCheckCommand(SwerveCheckTypes.CLOCKWISE),
            getSwerveCheckCommand(SwerveCheckTypes.COUNTERCLOCKWISE))
        .andThen(Commands.runOnce(() -> this.drive(0.0, 0.0, 0.0, true, false), this));
  }

  public void setDriveToPoseCanceled(boolean canceled) {
    this.driveToPoseCanceled = canceled;
  }

  public boolean getDriveToPoseCanceled() {
    return this.driveToPoseCanceled;
  }

  public boolean isTilted() {
    boolean isTilted =
        this.inputs.drivetrain.rollDeg > TILT_THRESHOLD_DEG
            || this.inputs.drivetrain.rollDeg < -TILT_THRESHOLD_DEG
            || this.inputs.drivetrain.pitchDeg > TILT_THRESHOLD_DEG
            || this.inputs.drivetrain.pitchDeg < -TILT_THRESHOLD_DEG;
    if (isTilted) {
      LEDs.getInstance().requestState(LEDs.States.UNTILTING_ROBOT);
    }

    return isTilted;
  }

  public void untilt() {
    double rollRad = Units.degreesToRadians(this.inputs.drivetrain.rollDeg);
    double pitchRad = Units.degreesToRadians(this.inputs.drivetrain.pitchDeg);

    double gravityX =
        (9.8 * Math.cos(pitchRad) * Math.cos(rollRad) * Math.sin(pitchRad) * Math.cos(pitchRad));
    double gravityY = (-9.8 * Math.cos(pitchRad) * Math.cos(rollRad) * Math.sin(rollRad));

    double heading = Math.atan2(gravityY, gravityX);
    double xVelocity = UNTILT_VELOCITY_MPS * (Math.cos(heading));
    double yVelocity = UNTILT_VELOCITY_MPS * (Math.sin(heading));

    this.drive(xVelocity, yVelocity, 0.0, false, false);
  }

  // method to convert swerve module number to location
  private String getSwerveLocation(int swerveModuleNumber) {
    switch (swerveModuleNumber) {
      case 0:
        return "FL";
      case 1:
        return "FR";
      case 2:
        return "BL";
      case 3:
        return "BR";
      default:
        return "UNKNOWN";
    }
  }

  /**
   * Checks the swerve module to see if its velocity and rotation are within the specified tolerance
   * of the specified values.
   *
   * @param swerveModuleNumber the swerve module number to check
   * @param angleTargetRot the target angle of the swerve module
   * @param angleToleranceRot the tolerance of the angle
   * @param velocityTargetMPS the target velocity of the swerve module
   * @param velocityToleranceMPS the tolerance of the velocity
   */
  private void checkSwerveModule(
      int swerveModuleNumber,
      double angleTargetRot,
      double angleToleranceRot,
      double velocityTargetMPS,
      double velocityToleranceMPS) {

    boolean isOffset = false;

    // Check to see if the direction is rotated properly
    // steerAbsolutePositionDeg is a value that is between (-180, 180]
    if (MathUtils.isNear(
        this.inputs.swerve[swerveModuleNumber].steerAbsolutePositionRot,
        angleTargetRot - 0.5,
        angleToleranceRot)) {
      isOffset = true;
    } else if (MathUtils.isNear(
        this.inputs.swerve[swerveModuleNumber].steerAbsolutePositionRot,
        angleTargetRot + 0.5,
        angleToleranceRot)) {
      isOffset = true;
    }
    // if not, add fault
    else if (!MathUtils.isNear(
        this.inputs.swerve[swerveModuleNumber].steerAbsolutePositionRot,
        angleTargetRot,
        angleToleranceRot)) {
      FaultReporter.getInstance()
          .addFault(
              SUBSYSTEM_NAME,
              "[System Check] Swerve module "
                  + getSwerveLocation(swerveModuleNumber)
                  + " not rotating in the threshold as expected. Should be: "
                  + angleTargetRot
                  + " is: "
                  + inputs.swerve[swerveModuleNumber].steerAbsolutePositionRot);
    }

    // Checks the velocity of the swerve module depending on if there is an offset
    double velocityMeasuredMPS =
        inputs.drivetrain.swerveMeasuredVelocities[swerveModuleNumber].velocity;
    if (!isOffset) {
      if (!MathUtils.isNear(velocityMeasuredMPS, velocityTargetMPS, velocityToleranceMPS)) {
        FaultReporter.getInstance()
            .addFault(
                SUBSYSTEM_NAME,
                "[System Check] Swerve module "
                    + getSwerveLocation(swerveModuleNumber)
                    + " not moving as fast as expected. Should be: "
                    + velocityTargetMPS
                    + " is: "
                    + velocityMeasuredMPS);
      }
    } else { // if there is an offset, check the velocity in the opposite direction
      if (!MathUtils.isNear(velocityMeasuredMPS, -velocityTargetMPS, velocityToleranceMPS)) {
        FaultReporter.getInstance()
            .addFault(
                SUBSYSTEM_NAME,
                "[System Check] Swerve module "
                    + getSwerveLocation(swerveModuleNumber)
                    + " not moving as fast as expected. REVERSED Should be: "
                    + velocityTargetMPS
                    + " is: "
                    + velocityMeasuredMPS);
      }
    }
  }

  private Command getSwerveCheckCommand(SwerveCheckTypes type) {

    double xVelocityMPS;
    double yVelocityMPS;
    double rotationalVelocityRadiansPerSecond;

    double angleTargetRot;
    double velocityTargetMPS;

    switch (type) {
      case LEFT:
        xVelocityMPS = 0.0;
        yVelocityMPS = 1.0;
        rotationalVelocityRadiansPerSecond = 0.0;
        velocityTargetMPS = 1.0;
        angleTargetRot = Units.degreesToRotations(90.0);
        break;
      case RIGHT:
        xVelocityMPS = 0.0;
        yVelocityMPS = -1.0;
        rotationalVelocityRadiansPerSecond = 0.0;
        velocityTargetMPS = -1.0;
        angleTargetRot = Units.degreesToRotations(90.0);
        break;
      case FORWARD:
        xVelocityMPS = 1.0;
        yVelocityMPS = 0.0;
        rotationalVelocityRadiansPerSecond = 0.0;
        velocityTargetMPS = 1.0;
        angleTargetRot = Units.degreesToRotations(0.0);
        break;
      case BACKWARD:
        xVelocityMPS = -1.0;
        yVelocityMPS = 0.0;
        rotationalVelocityRadiansPerSecond = 0.0;
        velocityTargetMPS = -1.0;
        angleTargetRot = Units.degreesToRotations(0.0);
        break;
      case CLOCKWISE:
        return Commands.parallel(
                Commands.run(() -> this.drive(0.0, 0.0, -Math.PI, false, false), this),
                Commands.waitSeconds(1)
                    .andThen(
                        Commands.runOnce(
                            () -> {
                              checkSwerveModule(
                                  0,
                                  Units.degreesToRotations(135.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  -0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                              checkSwerveModule(
                                  1,
                                  Units.degreesToRotations(45.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  -0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                              checkSwerveModule(
                                  2,
                                  Units.degreesToRotations(45.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                              checkSwerveModule(
                                  3,
                                  Units.degreesToRotations(135.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                            })))
            .withTimeout(1);
      case COUNTERCLOCKWISE:
        return Commands.parallel(
                Commands.run(() -> this.drive(0.0, 0.0, Math.PI, false, false), this),
                Commands.waitSeconds(1)
                    .andThen(
                        Commands.runOnce(
                            () -> {
                              checkSwerveModule(
                                  0,
                                  Units.degreesToRotations(135.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                              checkSwerveModule(
                                  1,
                                  Units.degreesToRotations(45.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                              checkSwerveModule(
                                  2,
                                  Units.degreesToRotations(45.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  -0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                              checkSwerveModule(
                                  3,
                                  Units.degreesToRotations(135.0),
                                  SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                  -0.38 * Math.PI,
                                  SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                            })))
            .withTimeout(1);
      default:
        xVelocityMPS = 0.0;
        yVelocityMPS = 0.0;
        rotationalVelocityRadiansPerSecond = 0.0;
        velocityTargetMPS = 0.0;
        angleTargetRot = Units.degreesToRotations(0.0);
        break;
    }

    return Commands.parallel(
            Commands.run(
                () ->
                    this.drive(
                        xVelocityMPS,
                        yVelocityMPS,
                        rotationalVelocityRadiansPerSecond,
                        false,
                        false),
                this),
            Commands.waitSeconds(1)
                .andThen(
                    Commands.runOnce(
                        () -> {
                          for (int i = 0; i < this.inputs.swerve.length; i++) {
                            checkSwerveModule(
                                i,
                                angleTargetRot,
                                SYSTEM_TEST_ANGLE_TOLERANCE_ROT,
                                velocityTargetMPS,
                                SYSTEM_TEST_VELOCITY_TOLERANCE_MPS);
                          }
                        })))
        .withTimeout(2);
  }

  private enum SwerveCheckTypes {
    LEFT,
    RIGHT,
    FORWARD,
    BACKWARD,
    CLOCKWISE,
    COUNTERCLOCKWISE
  }
}
