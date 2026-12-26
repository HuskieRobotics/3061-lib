package first.lib.swerve_drivetrain;

import static first.lib.swerve_drivetrain.SwerveDrivetrainConstants.*;
import static first.robot.Constants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.DeviceEnableValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants.PigeonArrangement;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.lib.RobotConfig;
import first.lib.energy.EnergyMonitor;
import first.lib.phoenix6.Phoenix6Util;
import first.lib.subsystem.FaultReporter;
import first.lib.swerve_drivetrain.SwerveDrivetrainConstants.SysIDCharacterizationMode;
import first.lib.swerve_drivetrain.swerve.SwerveConstants;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.RobotOdometry;
import first.robot.Constants;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.imu.OnboardIMU.MountOrientation;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

@java.lang.SuppressWarnings({"java:S1450"})
public class SwerveDrivetrainIOCTRE extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2>
    implements SwerveDrivetrainIO {

  static class CustomSlotGains extends Slot0Configs {
    public CustomSlotGains(double kP, double kI, double kD, double kA, double kV, double kS) {
      this.kP = kP;
      this.kI = kI;
      this.kD = kD;
      this.kA = kA;
      this.kV = kV;
      this.kS = kS;
    }
  }

  /*
   * If TUNING is set to true in Constants.java, the following tunables will be available in
   * AdvantageScope. This enables efficient tuning of PID coefficients without restarting the code.
   */
  private final LoggedTunableNumber driveKp =
      new LoggedTunableNumber("Drivetrain/DriveKp", RobotConfig.getInstance().getSwerveDriveKP());
  private final LoggedTunableNumber driveKi =
      new LoggedTunableNumber("Drivetrain/DriveKi", RobotConfig.getInstance().getSwerveDriveKI());
  private final LoggedTunableNumber driveKd =
      new LoggedTunableNumber("Drivetrain/DriveKd", RobotConfig.getInstance().getSwerveDriveKD());
  private final LoggedTunableNumber driveKs =
      new LoggedTunableNumber("Drivetrain/DriveKs", RobotConfig.getInstance().getDriveKS());
  private final LoggedTunableNumber driveKv =
      new LoggedTunableNumber("Drivetrain/DriveKv", RobotConfig.getInstance().getDriveKV());

  private final LoggedTunableNumber steerKp =
      new LoggedTunableNumber("Drivetrain/TurnKp", RobotConfig.getInstance().getSwerveAngleKP());
  private final LoggedTunableNumber steerKi =
      new LoggedTunableNumber("Drivetrain/TurnKi", RobotConfig.getInstance().getSwerveAngleKI());
  private final LoggedTunableNumber steerKd =
      new LoggedTunableNumber("Drivetrain/TurnKd", RobotConfig.getInstance().getSwerveAngleKD());

  /*
   * The drive motors' supply current limits are tunable to quickly compare limits by running the
   * same drill with each and comparing the energy used, time at the limit, and battery voltage. The
   * names avoid "SupplyCurrent" so that they don't match log analysis patterns for measured supply
   * current (e.g., '*SupplyCurrent*').
   */
  private final LoggedTunableNumber driveSupplyLimitAmps =
      new LoggedTunableNumber(
          "Drivetrain/DriveSupplyLimitAmps", SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT);
  private final LoggedTunableNumber driveSupplyLowerLimitAmps =
      new LoggedTunableNumber(
          "Drivetrain/DriveSupplyLowerLimitAmps", SwerveConstants.DRIVE_CONTINUOUS_CURRENT_LIMIT);
  private final LoggedTunableNumber driveSupplyLowerTimeSecs =
      new LoggedTunableNumber(
          "Drivetrain/DriveSupplyLowerTimeSecs", SwerveConstants.DRIVE_PEAK_CURRENT_DURATION);

  // the drive motors' supply current limits that were most recently applied to all drive motors
  private double appliedDriveSupplyLimitAmps = SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT;
  private double appliedDriveSupplyLowerLimitAmps = SwerveConstants.DRIVE_CONTINUOUS_CURRENT_LIMIT;
  private double appliedDriveSupplyLowerTimeSecs = SwerveConstants.DRIVE_PEAK_CURRENT_DURATION;
  private final Alert driveCurrentLimitsAlert =
      new Alert(
          "drivetrainCurrentLimitsApplication",
          "Failed to apply the drive motors' supply current limits",
          Alert.Level.HIGH);

  protected static final LoggedTunableNumber driveFacingAngleThetaKp =
      new LoggedTunableNumber(
          "Drivetrain/DriveFacingAngle/ThetaKp",
          RobotConfig.getInstance().getDriveFacingAngleThetaKP());
  protected static final LoggedTunableNumber driveFacingAngleThetaKi =
      new LoggedTunableNumber(
          "Drivetrain/DriveFacingAngle/ThetaKi",
          RobotConfig.getInstance().getDriveFacingAngleThetaKI());
  protected static final LoggedTunableNumber driveFacingAngleThetaKd =
      new LoggedTunableNumber(
          "Drivetrain/DriveFacingAngle/ThetaKd",
          RobotConfig.getInstance().getDriveFacingAngleThetaKD());

  private static final CustomSlotGains steerGains =
      new CustomSlotGains(
          RobotConfig.getInstance().getSwerveAngleKP(),
          RobotConfig.getInstance().getSwerveAngleKI(),
          RobotConfig.getInstance().getSwerveAngleKD(),
          RobotConfig.getInstance().getSwerveAngleKA(),
          RobotConfig.getInstance().getSwerveAngleKV(),
          RobotConfig.getInstance().getSwerveAngleKS());
  private static final CustomSlotGains driveGains =
      new CustomSlotGains(
          RobotConfig.getInstance().getSwerveDriveKP(),
          RobotConfig.getInstance().getSwerveDriveKI(),
          RobotConfig.getInstance().getSwerveDriveKD(),
          RobotConfig.getInstance().getDriveKA(),
          RobotConfig.getInstance().getDriveKV(),
          RobotConfig.getInstance().getDriveKS());

  // The closed-loop output type to use for the steer motors
  // This affects the PID/FF gains for the steer motors
  private static final ClosedLoopOutputType steerClosedLoopOutput = getSteerClosedLoopOutputType();

  // The closed-loop output type to use for the drive motors
  // This affects the PID/FF gains for the drive motors
  private static final ClosedLoopOutputType driveClosedLoopOutput = getDriveClosedLoopOutputType();

  private static final double COUPLE_RATIO =
      RobotConfig.getInstance().getAzimuthSteerCouplingRatio();
  private static final double STEER_INERTIA = 0.01;
  // The simulated inertia that each drive motor turns, at the wheel, in kg*m^2. CTRE's swerve
  // simulation turns each drive motor against its own inertia, with nothing linking the modules to
  // the chassis, so no single value is right. A quarter of the robot's mass at the wheel's radius
  // makes straight-line acceleration realistic. But each module then has to accelerate that mass
  // whenever its speed changes while the robot translates and rotates at once, which a real chassis
  // doesn't, and the lag drove the simulated robot far off course (about 20 degrees at full speed
  // and full rotation, against about 8 with this value). This value, the swerve project
  // generator's, stands for the wheel and the gearbox; as a result, the simulated robot accelerates
  // in a straight line about three times as fast as the real one. Only the simulation uses it.
  private static final double DRIVE_INERTIA = 0.01;

  // Simulated voltage necessary to overcome friction
  private static final Voltage STEER_FRICTION_VOLTAGE = Volts.of(0.2);
  private static final Voltage DRIVE_FRICTION_VOLTAGE = Volts.of(0.2);

  // Phoenix assumes a Pigeon 3 unless told otherwise
  private static final SwerveDrivetrainConstants<Pigeon2Configuration> drivetrainConstants =
      new SwerveDrivetrainConstants<Pigeon2Configuration>()
          .withPigeonType(PigeonArrangement.Pigeon2)
          .withPigeonId(RobotConfig.getInstance().getGyroCANID())
          .withNetwork(RobotConfig.getInstance().getSwerveCANBus())
          .withPigeonConfigs(RobotConfig.getInstance().getPigeonConfigForSwerveDrivetrain());

  private static final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      frontModulesConstantCreator =
          new SwerveModuleConstantsFactory<
                  TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
              .withDriveMotorInitialConfigs(
                  new TalonFXConfiguration()
                      .withCurrentLimits(
                          new CurrentLimitsConfigs()
                              .withSupplyCurrentLimit(SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT)
                              .withSupplyCurrentLowerLimit(
                                  SwerveConstants.DRIVE_CONTINUOUS_CURRENT_LIMIT)
                              .withSupplyCurrentLowerTime(
                                  SwerveConstants.DRIVE_PEAK_CURRENT_DURATION)
                              .withSupplyCurrentLimitEnable(
                                  SwerveConstants.DRIVE_ENABLE_CURRENT_LIMIT)))
              .withSteerMotorInitialConfigs(
                  new TalonFXConfiguration()
                      .withCurrentLimits(
                          new CurrentLimitsConfigs()
                              .withSupplyCurrentLimit(SwerveConstants.ANGLE_PEAK_CURRENT_LIMIT)
                              .withSupplyCurrentLowerLimit(
                                  SwerveConstants.ANGLE_CONTINUOUS_CURRENT_LIMIT)
                              .withSupplyCurrentLowerTime(
                                  SwerveConstants.ANGLE_PEAK_CURRENT_DURATION)
                              .withSupplyCurrentLimitEnable(
                                  SwerveConstants.ANGLE_ENABLE_CURRENT_LIMIT)
                              .withStatorCurrentLimit(SwerveConstants.ANGLE_PEAK_CURRENT_LIMIT)
                              .withStatorCurrentLimitEnable(
                                  SwerveConstants.ANGLE_ENABLE_CURRENT_LIMIT)))
              .withDriveMotorGearRatio(
                  RobotConfig.getInstance().getFrontSwerveConstants().getDriveGearRatio())
              .withSteerMotorGearRatio(
                  RobotConfig.getInstance().getFrontSwerveConstants().getAngleGearRatio())
              .withWheelRadius(RobotConfig.getInstance().getWheelRadiusMeters())
              .withSlipCurrent(SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT)
              .withSteerMotorGains(steerGains)
              .withDriveMotorGains(driveGains)
              .withSteerMotorClosedLoopOutput(steerClosedLoopOutput)
              .withDriveMotorClosedLoopOutput(driveClosedLoopOutput)
              .withSpeedAt12Volts(RobotConfig.getInstance().getRobotMaxVelocityMPS())
              .withSteerInertia(STEER_INERTIA)
              .withDriveInertia(DRIVE_INERTIA)
              .withSteerFrictionVoltage(STEER_FRICTION_VOLTAGE)
              .withDriveFrictionVoltage(DRIVE_FRICTION_VOLTAGE)
              .withFeedbackSource(SteerFeedbackType.FusedCANcoder)
              .withCouplingGearRatio(
                  COUPLE_RATIO); // Every 1 rotation of the azimuth results in couple ratio drive
  // turns

  private static final SwerveModuleConstantsFactory<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      backModulesConstantCreator =
          new SwerveModuleConstantsFactory<
                  TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
              .withDriveMotorInitialConfigs(
                  new TalonFXConfiguration()
                      .withCurrentLimits(
                          new CurrentLimitsConfigs()
                              .withSupplyCurrentLimit(SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT)
                              .withSupplyCurrentLowerLimit(
                                  SwerveConstants.DRIVE_CONTINUOUS_CURRENT_LIMIT)
                              .withSupplyCurrentLowerTime(
                                  SwerveConstants.DRIVE_PEAK_CURRENT_DURATION)
                              .withSupplyCurrentLimitEnable(
                                  SwerveConstants.DRIVE_ENABLE_CURRENT_LIMIT)))
              .withSteerMotorInitialConfigs(
                  new TalonFXConfiguration()
                      .withCurrentLimits(
                          new CurrentLimitsConfigs()
                              .withSupplyCurrentLimit(SwerveConstants.ANGLE_PEAK_CURRENT_LIMIT)
                              .withSupplyCurrentLowerLimit(
                                  SwerveConstants.ANGLE_CONTINUOUS_CURRENT_LIMIT)
                              .withSupplyCurrentLowerTime(
                                  SwerveConstants.ANGLE_PEAK_CURRENT_DURATION)
                              .withSupplyCurrentLimitEnable(
                                  SwerveConstants.ANGLE_ENABLE_CURRENT_LIMIT)
                              .withStatorCurrentLimit(SwerveConstants.ANGLE_PEAK_CURRENT_LIMIT)
                              .withStatorCurrentLimitEnable(
                                  SwerveConstants.ANGLE_ENABLE_CURRENT_LIMIT)))
              .withDriveMotorGearRatio(
                  RobotConfig.getInstance().getBackSwerveConstants().getDriveGearRatio())
              .withSteerMotorGearRatio(
                  RobotConfig.getInstance().getBackSwerveConstants().getAngleGearRatio())
              .withWheelRadius(RobotConfig.getInstance().getWheelRadiusMeters())
              .withSlipCurrent(SwerveConstants.DRIVE_PEAK_CURRENT_LIMIT)
              .withSteerMotorGains(steerGains)
              .withDriveMotorGains(driveGains)
              .withSteerMotorClosedLoopOutput(steerClosedLoopOutput)
              .withDriveMotorClosedLoopOutput(driveClosedLoopOutput)
              .withSpeedAt12Volts(RobotConfig.getInstance().getRobotMaxVelocityMPS())
              .withSteerInertia(STEER_INERTIA)
              .withDriveInertia(DRIVE_INERTIA)
              .withSteerFrictionVoltage(STEER_FRICTION_VOLTAGE)
              .withDriveFrictionVoltage(DRIVE_FRICTION_VOLTAGE)
              .withFeedbackSource(SteerFeedbackType.FusedCANcoder)
              .withCouplingGearRatio(
                  COUPLE_RATIO); // Every 1 rotation of the azimuth results in couple ratio drive
  // turns

  private static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      frontLeft =
          frontModulesConstantCreator.createModuleConstants(
              RobotConfig.getInstance().getSwerveSteerMotorCANIDs()[0],
              RobotConfig.getInstance().getSwerveDriveMotorCANIDs()[0],
              RobotConfig.getInstance().getSwerveSteerEncoderCANIDs()[0],
              RobotConfig.getInstance().getSwerveSteerOffsetsRots()[0],
              RobotConfig.getInstance().getWheelbaseMeters() / 2.0,
              RobotConfig.getInstance().getTrackwidthMeters() / 2.0,
              !RobotConfig.getInstance().getFrontSwerveConstants().isDriveMotorInverted(),
              RobotConfig.getInstance().getFrontSwerveConstants().isAngleMotorInverted(),
              false);
  private static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      frontRight =
          frontModulesConstantCreator.createModuleConstants(
              RobotConfig.getInstance().getSwerveSteerMotorCANIDs()[1],
              RobotConfig.getInstance().getSwerveDriveMotorCANIDs()[1],
              RobotConfig.getInstance().getSwerveSteerEncoderCANIDs()[1],
              RobotConfig.getInstance().getSwerveSteerOffsetsRots()[1],
              RobotConfig.getInstance().getWheelbaseMeters() / 2.0,
              RobotConfig.getInstance().getTrackwidthMeters() / -2.0,
              RobotConfig.getInstance().getFrontSwerveConstants().isDriveMotorInverted(),
              RobotConfig.getInstance().getFrontSwerveConstants().isAngleMotorInverted(),
              false);
  private static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      backLeft =
          backModulesConstantCreator.createModuleConstants(
              RobotConfig.getInstance().getSwerveSteerMotorCANIDs()[2],
              RobotConfig.getInstance().getSwerveDriveMotorCANIDs()[2],
              RobotConfig.getInstance().getSwerveSteerEncoderCANIDs()[2],
              RobotConfig.getInstance().getSwerveSteerOffsetsRots()[2],
              RobotConfig.getInstance().getWheelbaseMeters() / -2.0,
              RobotConfig.getInstance().getTrackwidthMeters() / 2.0,
              !RobotConfig.getInstance().getBackSwerveConstants().isDriveMotorInverted(),
              RobotConfig.getInstance().getBackSwerveConstants().isAngleMotorInverted(),
              false);
  private static final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      backRight =
          backModulesConstantCreator.createModuleConstants(
              RobotConfig.getInstance().getSwerveSteerMotorCANIDs()[3],
              RobotConfig.getInstance().getSwerveDriveMotorCANIDs()[3],
              RobotConfig.getInstance().getSwerveSteerEncoderCANIDs()[3],
              RobotConfig.getInstance().getSwerveSteerOffsetsRots()[3],
              RobotConfig.getInstance().getWheelbaseMeters() / -2.0,
              RobotConfig.getInstance().getTrackwidthMeters() / -2.0,
              RobotConfig.getInstance().getBackSwerveConstants().isDriveMotorInverted(),
              RobotConfig.getInstance().getBackSwerveConstants().isAngleMotorInverted(),
              false);

  private Translation2d centerOfRotation;
  private ChassisVelocities targetChassisVelocities;

  private SwerveRequest.RobotCentric driveRobotCentricRequest = new SwerveRequest.RobotCentric();
  private SwerveRequest.FieldCentric driveFieldCentricRequest = new SwerveRequest.FieldCentric();
  private SwerveRequest.FieldCentricFacingAngle driveFacingAngleRequest =
      new SwerveRequest.FieldCentricFacingAngle();
  private SwerveRequest.SwerveDriveBrake brakeRequest = new SwerveRequest.SwerveDriveBrake();
  private SwerveRequest.PointWheelsAt pointRequest = new SwerveRequest.PointWheelsAt();
  private SwerveRequest.ApplyRobotVelocity applyRobotVelocityRequest =
      new SwerveRequest.ApplyRobotVelocity();
  // a request's fields persist between uses, so applying velocities without feedforwards needs its
  // own request; otherwise, the last wheel force feedforwards applied would continue to be applied
  private SwerveRequest.ApplyRobotVelocity applyRobotVelocityWithoutFeedforwardsRequest =
      new SwerveRequest.ApplyRobotVelocity();

  /* Swerve requests to apply during SysId characterization */
  private final SwerveRequest.SysIdSwerveTranslation translationCharacterizationVolts =
      new SwerveRequest.SysIdSwerveTranslation();
  private final SysIdSwerveTranslation_Torque translationCharacterizationCurrent =
      new SysIdSwerveTranslation_Torque();
  private final SwerveRequest.SysIdSwerveSteerGains steerCharacterizationVolts =
      new SwerveRequest.SysIdSwerveSteerGains();
  private final SysIdSwerveSteerGains_Torque steerCharacterizationCurrent =
      new SysIdSwerveSteerGains_Torque();
  private final SwerveRequest.SysIdSwerveRotation rotationCharacterization =
      new SwerveRequest.SysIdSwerveRotation();

  // queues for odometry updates from CTRE's thread
  private final Lock odometryLock = new ReentrantLock();
  List<Queue<Double>> drivePositionQueues = new ArrayList<>();
  List<Queue<Double>> steerPositionQueues = new ArrayList<>();
  Queue<Double> continuousGyroYawQueue;
  Queue<Double> rawHeadingQueue;
  Queue<Double> timestampQueue;

  // incremented whenever the queues are full and the oldest sample has to be evicted; a non-zero
  // value means a loop overrun exceeded ODOMETRY_QUEUE_CAPACITY_SECONDS of buffering
  private int droppedOdometrySampleCount = 0;

  // gyro status signals
  private StatusSignal<Angle> odometryYawStatusSignal;
  private StatusSignal<Angle> yawStatusSignal;
  private StatusSignal<Angle> pitchStatusSignal;
  private StatusSignal<Angle> rollStatusSignal;
  private StatusSignal<LinearAcceleration> xAccelStatusSignal;
  private StatusSignal<LinearAcceleration> yAccelStatusSignal;
  private StatusSignal<LinearAcceleration> zAccelStatusSignal;
  private StatusSignal<Double> xGravityStatusSignal;
  private StatusSignal<Double> yGravityStatusSignal;
  private StatusSignal<Double> zGravityStatusSignal;
  private final Debouncer connectedDebouncer = new Debouncer(0.5);

  // SystemCore's onboard IMU. The mount orientation given here only selects which of the IMU's yaw
  // and angle readings OnboardIMU returns; its acceleration, the only reading used, is always along
  // the IMU's own axes. How SystemCore is actually mounted still decides which of those axes is
  // vertical, which is why HorizontalAccelerationEstimator finds the vertical from the readings.
  private final OnboardIMU systemCoreIMU = new OnboardIMU(MountOrientation.FLAT);

  private TorqueCurrentFOC driveCurrentRequest = new TorqueCurrentFOC(0);

  // brake mode
  private static final Executor brakeModeExecutor = Executors.newFixedThreadPool(1);

  // simulation
  private static final double SIM_LOOP_PERIOD = 0.005; // 5 ms
  private double lastSimTime;

  class ModuleStatusSignals {
    StatusSignal<DeviceEnableValue> driveEnabled;
    StatusSignal<Current> driveStatorCurrent;
    StatusSignal<Current> driveSupplyCurrent;
    StatusSignal<Temperature> driveTemp;
    StatusSignal<Voltage> driveVoltage;
    StatusSignal<Angle> driveRotations;

    StatusSignal<Angle> steerAbsolutePositionRot;
    StatusSignal<DeviceEnableValue> steerEnabled;
    StatusSignal<Current> steerStatorCurrent;
    StatusSignal<Current> steerSupplyCurrent;
    StatusSignal<Temperature> steerTemp;

    private final double driveGearRatio;

    ModuleStatusSignals(SwerveModule<TalonFX, TalonFX, CANcoder> module, double driveGearRatio) {
      this.driveGearRatio = driveGearRatio;

      driveEnabled = module.getDriveMotor().getDeviceEnable();
      driveStatorCurrent = module.getDriveMotor().getStatorCurrent();
      driveSupplyCurrent = module.getDriveMotor().getSupplyCurrent();
      driveTemp = module.getDriveMotor().getDeviceTemp();
      driveVoltage = module.getDriveMotor().getMotorVoltage();
      driveRotations = module.getDriveMotor().getPosition();

      steerAbsolutePositionRot = module.getEncoder().getAbsolutePosition();

      steerEnabled = module.getSteerMotor().getDeviceEnable();
      steerStatorCurrent = module.getSteerMotor().getStatorCurrent();
      steerSupplyCurrent = module.getSteerMotor().getSupplyCurrent();
      steerTemp = module.getSteerMotor().getDeviceTemp();

      Phoenix6Util.registerSignals(
          module.getDriveMotor().getNetwork(),
          driveEnabled,
          driveStatorCurrent,
          driveSupplyCurrent,
          driveTemp,
          driveVoltage,
          driveRotations,
          steerAbsolutePositionRot,
          steerEnabled,
          steerStatorCurrent,
          steerSupplyCurrent,
          steerTemp);

      // In tuning mode, the SysId routines need each motor's position, velocity, and output
      // (voltage or torque current) in the hoot log; exempt them from CAN bus utilization
      // optimization. The positions and velocities that the odometry thread uses remain at the
      // odometry frequency.
      if (TUNING_MODE) {
        for (TalonFX motor : new TalonFX[] {module.getDriveMotor(), module.getSteerMotor()}) {
          Phoenix6Util.exemptFromOptimization(
              motor.getPosition(),
              motor.getVelocity(),
              motor.getMotorVoltage(),
              motor.getTorqueCurrent());
        }
      }
    }

    private void updateSwerveModuleInputs(SwerveIOInputs inputs) {
      inputs.driveEnabled = driveEnabled.getValue() == DeviceEnableValue.Enabled;
      inputs.driveStatorCurrent = driveStatorCurrent.getValueAsDouble();
      inputs.driveSupplyCurrent = driveSupplyCurrent.getValueAsDouble();
      inputs.driveTemp = driveTemp.getValueAsDouble();
      inputs.driveVoltage = driveVoltage.getValueAsDouble();

      inputs.steerAbsolutePositionRot = steerAbsolutePositionRot.getValueAsDouble();

      inputs.steerEnabled = steerEnabled.getValue() == DeviceEnableValue.Enabled;
      inputs.steerStatorCurrent = steerStatorCurrent.getValueAsDouble();
      inputs.steerSupplyCurrent = steerSupplyCurrent.getValueAsDouble();
      inputs.steerTemp = steerTemp.getValueAsDouble();

      if (TUNING_MODE) {
        // CTRE forces the drive motor's SensorToMechanismRatio to 1.0, so the position is in rotor
        // rotations; divide by this module's gear ratio (which may differ between the front and
        // back modules) to convert to wheel rotations
        inputs.driveWheelRotations = driveRotations.getValueAsDouble() / driveGearRatio;
      }
    }
  }

  private final ModuleStatusSignals[] moduleStatusSignals = new ModuleStatusSignals[4];

  /** Creates a new Drivetrain subsystem. */
  public SwerveDrivetrainIOCTRE() {
    super(
        TalonFX::new,
        TalonFX::new,
        CANcoder::new,
        Pigeon2::new,
        drivetrainConstants,
        RobotConfig.getInstance().getOdometryUpdateFrequency(),
        frontLeft,
        frontRight,
        backLeft,
        backRight);

    // must be in the same order as the modules passed to the constructor above
    double[] driveGearRatios = {
      frontLeft.DriveMotorGearRatio,
      frontRight.DriveMotorGearRatio,
      backLeft.DriveMotorGearRatio,
      backRight.DriveMotorGearRatio
    };
    for (int i = 0; i < this.getModules().length; i++) {
      this.moduleStatusSignals[i] = new ModuleStatusSignals(this.getModule(i), driveGearRatios[i]);
    }

    this.centerOfRotation = new Translation2d(); // default to (0,0)

    this.targetChassisVelocities = new ChassisVelocities(0.0, 0.0, 0.0);

    // configure PID for drive facing angle
    this.driveFacingAngleRequest.HeadingController.setPID(
        driveFacingAngleThetaKp.get(),
        driveFacingAngleThetaKi.get(),
        driveFacingAngleThetaKd.get());
    this.driveFacingAngleRequest.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

    // always define the field's positive x axis (0°, towards the blue alliance wall from 2027) as
    // "forward", which CTRE names the red alliance's perspective; the SwerveDrivetrain subsystem
    // handles the definition of forward based on the current alliance
    this.driveFacingAngleRequest.ForwardPerspective =
        SwerveRequest.ForwardPerspectiveValue.RedAlliance;
    this.driveFieldCentricRequest.ForwardPerspective =
        SwerveRequest.ForwardPerspectiveValue.RedAlliance;

    // create queues for updates from CTRE's odometry thread; size them to hold
    // ODOMETRY_QUEUE_CAPACITY_SECONDS worth of samples so that a loop overrun does not overflow
    // them
    int queueCapacity =
        (int)
            Math.ceil(
                RobotConfig.getInstance().getOdometryUpdateFrequency()
                    * ODOMETRY_QUEUE_CAPACITY_SECONDS);
    for (int i = 0; i < 4; i++) {
      this.drivePositionQueues.add(new ArrayBlockingQueue<>(queueCapacity));
      this.steerPositionQueues.add(new ArrayBlockingQueue<>(queueCapacity));
    }
    this.continuousGyroYawQueue = new ArrayBlockingQueue<>(queueCapacity);
    this.rawHeadingQueue = new ArrayBlockingQueue<>(queueCapacity);
    this.timestampQueue = new ArrayBlockingQueue<>(queueCapacity);

    this.registerTelemetry(this::updateTelemetry);

    this.odometryYawStatusSignal = this.getPigeon().getYaw().clone();

    // log the yaw signal's update frequency once to confirm that the yaw is sent at least as often
    // as the odometry loop runs; otherwise, consecutive continuous yaw samples repeat a value
    // FIXME: remove this once verified on a real robot
    double yawUpdateFrequencyHz = this.odometryYawStatusSignal.getAppliedUpdateFrequency();
    Logger.recordOutput(SUBSYSTEM_NAME + "/YawUpdateFrequencyHz", yawUpdateFrequencyHz);
    Logger.recordOutput(SUBSYSTEM_NAME + "/OdometryFrequencyHz", this.getOdometryFrequency());
    System.out.printf(
        "Drivetrain: Pigeon yaw update frequency %.1f Hz; odometry frequency %.1f Hz%n",
        yawUpdateFrequencyHz, this.getOdometryFrequency());

    this.yawStatusSignal = this.getPigeon().getYaw();
    this.rollStatusSignal = this.getPigeon().getRoll();
    this.pitchStatusSignal = this.getPigeon().getPitch();
    this.xAccelStatusSignal = this.getPigeon().getAccelerationX();
    this.yAccelStatusSignal = this.getPigeon().getAccelerationY();
    this.zAccelStatusSignal = this.getPigeon().getAccelerationZ();
    this.xGravityStatusSignal = this.getPigeon().getGravityVectorX();
    this.yGravityStatusSignal = this.getPigeon().getGravityVectorY();
    this.zGravityStatusSignal = this.getPigeon().getGravityVectorZ();

    Phoenix6Util.registerSignals(
        this.getPigeon().getNetwork(),
        yawStatusSignal,
        rollStatusSignal,
        pitchStatusSignal,
        xAccelStatusSignal,
        yAccelStatusSignal,
        zAccelStatusSignal,
        xGravityStatusSignal,
        yGravityStatusSignal,
        zGravityStatusSignal);

    // register all drivetrain-related devices with FaultReporter; the drive and steer motors are
    // in separate energy groups so that their current limits can be tuned separately
    FaultReporter.getInstance().registerHardware(SUBSYSTEM_NAME, "Pigeon", this.getPigeon());
    String[] moduleLabels = {"FL", "FR", "BL", "BR"};
    for (int i = 0; i < moduleLabels.length; i++) {
      SwerveModule<TalonFX, TalonFX, CANcoder> module = this.getModule(i);
      FaultReporter.getInstance()
          .registerHardware(
              SUBSYSTEM_NAME,
              moduleLabels[i] + " Drive",
              module.getDriveMotor(),
              EnergyMonitor.DRIVE_GROUP);
      FaultReporter.getInstance()
          .registerHardware(
              SUBSYSTEM_NAME,
              moduleLabels[i] + " Steer",
              module.getSteerMotor(),
              EnergyMonitor.STEER_GROUP);
      FaultReporter.getInstance()
          .registerHardware(SUBSYSTEM_NAME, moduleLabels[i] + " Encoder", module.getEncoder());
    }

    if (Constants.getMode() == Constants.Mode.SIM) {
      startSimThread();
    }
  }

  /**
   * Adds a sample to one of the odometry queues, evicting the oldest sample if the queue is full.
   *
   * <p>The queues hold absolute measurements rather than deltas, so the newest sample is the most
   * valuable: it is the one that determines the robot's current pose, and the Drivetrain subsystem
   * computes its wheel deltas across whatever gaps remain. Queue#offer discards the sample being
   * added when the queue is full, which is therefore backwards.
   *
   * <p>The Drivetrain subsystem reads the drained arrays by a common index, so they must stay the
   * same length. Every queue has the same capacity and receives exactly one sample per invocation
   * of updateTelemetry, so they all evict on the same invocation and stay aligned.
   *
   * @param queue the queue to add the sample to
   * @param sample the sample to add
   * @return true if the oldest sample had to be evicted to make room
   */
  /**
   * Removes every sample from the specified queue and returns them, oldest first. This is a plain
   * loop rather than a stream because it runs for every queue every iteration, and a stream creates
   * several objects of its own each time, which the garbage collector would have to clean up.
   *
   * @param queue the queue, which must be locked by the caller
   * @return the samples
   */
  private static double[] drain(Queue<Double> queue) {
    double[] samples = new double[queue.size()];
    for (int i = 0; i < samples.length; i++) {
      samples[i] = queue.poll();
    }
    return samples;
  }

  /**
   * Removes every angle, in degrees, from the specified queue and returns them as rotations, oldest
   * first. Refer to drain.
   *
   * @param degreesQueue the queue of angles in degrees, which must be locked by the caller
   * @return the rotations
   */
  private static Rotation2d[] drainRotations(Queue<Double> degreesQueue) {
    Rotation2d[] rotations = new Rotation2d[degreesQueue.size()];
    for (int i = 0; i < rotations.length; i++) {
      rotations[i] = Rotation2d.fromDegrees(degreesQueue.poll());
    }
    return rotations;
  }

  private boolean offerEvictingOldest(Queue<Double> queue, double sample) {
    if (queue.offer(sample)) {
      return false;
    }
    queue.poll();
    queue.offer(sample);
    return true;
  }

  private void updateTelemetry(SwerveDriveState state) {
    this.odometryLock.lock();
    try {
      // update and log the swerve modules telemetry
      for (int i = 0; i < state.ModuleVelocities.length; i++) {
        this.offerEvictingOldest(
            this.drivePositionQueues.get(i), state.ModulePositions[i].distance);
        this.offerEvictingOldest(
            this.steerPositionQueues.get(i), state.ModuleVelocities[i].angle.getDegrees());
      }

      this.offerEvictingOldest(this.rawHeadingQueue, state.RawHeading.getDegrees());

      this.offerEvictingOldest(
          this.continuousGyroYawQueue,
          this.odometryYawStatusSignal.refresh().getValue().in(Degrees));

      // From 2027, CTRE's timestamps (Utils.getCurrentTimeSeconds) and AdvantageKit's (WPILib's
      // monotonic clock) share a timebase; so, the sample's timestamp is logged as is. All of the
      // queues evict in lockstep, so count a dropped sample once, here.
      if (this.offerEvictingOldest(this.timestampQueue, state.Timestamp)) {
        this.droppedOdometrySampleCount++;
      }
    } finally {
      this.odometryLock.unlock();
    }
  }

  @Override
  public void updateInputs(SwerveDrivetrainIOInputsCollection inputs) {

    // update and log the swerve modules inputs
    for (int i = 0; i < this.moduleStatusSignals.length; i++) {
      this.moduleStatusSignals[i].updateSwerveModuleInputs(inputs.swerve[i]);
    }

    // Take a copy rather than calling getState. getState returns Phoenix's cached state object,
    // which the odometry thread overwrites in place at the odometry frequency without the lock
    // that getState holds. Arrays taken from it change after they are logged, so the subsystem
    // would act on values that differ from the logged inputs and replay would not reproduce what
    // ran; a single array could also mix modules from different samples. A copy also keeps every
    // field below from the same sample.
    SwerveDriveState state = this.getStateCopy();

    inputs.drivetrain.swerveModulePositions = state.ModulePositions;
    inputs.drivetrain.swerveMeasuredVelocities = state.ModuleVelocities;
    inputs.drivetrain.swerveReferenceVelocities = state.ModuleTargets;

    if (TUNING_MODE) {
      double averageMeasuredRotations = 0.0;
      double averageReferenceRotations = 0.0;
      double averageMeasuredSpeedMetersPerSecond = 0.0;
      double averageReferenceSpeedMetersPerSecond = 0.0;

      // to facilitate tuning, coerce the measured swerve module states' positions to 0 to 0.5 so
      // they can be compared to the reference positions; we coerce to 0.5 instead of 1.0 since the
      // swerve module may run the drive motor backward to move to a closer position.
      for (int i = 0; i < inputs.drivetrain.swerveMeasuredVelocities.length; i++) {
        averageMeasuredRotations +=
            toHalfRotation(inputs.drivetrain.swerveMeasuredVelocities[i].angle);
        averageReferenceRotations +=
            toHalfRotation(inputs.drivetrain.swerveReferenceVelocities[i].angle);
        averageMeasuredSpeedMetersPerSecond +=
            Math.abs(inputs.drivetrain.swerveMeasuredVelocities[i].velocity);
        averageReferenceSpeedMetersPerSecond +=
            Math.abs(inputs.drivetrain.swerveReferenceVelocities[i].velocity);
      }
      inputs.drivetrain.averageSwerveMeasuredAngle =
          Rotation2d.fromRotations(
              averageMeasuredRotations / inputs.drivetrain.swerveMeasuredVelocities.length);
      inputs.drivetrain.averageSwerveReferenceAngle =
          Rotation2d.fromRotations(
              averageReferenceRotations / inputs.drivetrain.swerveReferenceVelocities.length);
      inputs.drivetrain.averageSwerveMeasuredSpeed =
          averageMeasuredSpeedMetersPerSecond / inputs.drivetrain.swerveMeasuredVelocities.length;
      inputs.drivetrain.averageSwerveReferenceSpeed =
          averageReferenceSpeedMetersPerSecond / inputs.drivetrain.swerveReferenceVelocities.length;
    }

    inputs.drivetrain.referenceChassisVelocities =
        new ChassisVelocities(
            this.targetChassisVelocities.vx,
            this.targetChassisVelocities.vy,
            this.targetChassisVelocities.omega);
    inputs.drivetrain.measuredChassisVelocities = state.Velocity;

    inputs.drivetrain.averageDriveCurrent = this.getAverageDriveCurrent(inputs);
    // RawHeading is a Rotation2d; so, this is wrapped to [-180, 180] degrees (see yawDeg below for
    // the continuous yaw)
    inputs.drivetrain.rawHeadingDeg = state.RawHeading.getDegrees();

    inputs.drivetrain.gyroConnected =
        connectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(
                yawStatusSignal,
                pitchStatusSignal,
                rollStatusSignal,
                xAccelStatusSignal,
                yAccelStatusSignal,
                zAccelStatusSignal,
                xGravityStatusSignal,
                yGravityStatusSignal,
                zGravityStatusSignal));

    // the Pigeon's yaw is continuous; it isn't wrapped as a Rotation2d's angle is
    inputs.drivetrain.yawDeg = this.yawStatusSignal.getValue().in(Degrees);
    inputs.drivetrain.pitchDeg = this.pitchStatusSignal.getValue().in(Degrees);
    inputs.drivetrain.rollDeg = this.rollStatusSignal.getValue().in(Degrees);
    inputs.drivetrain.xAccelG = this.xAccelStatusSignal.getValue().in(Gs);
    inputs.drivetrain.yAccelG = this.yAccelStatusSignal.getValue().in(Gs);
    inputs.drivetrain.zAccelG = this.zAccelStatusSignal.getValue().in(Gs);

    // the measured acceleration includes gravity; subtract the gyro's estimate of the gravity
    // vector, as recommended by CTRE, to determine the acceleration of the robot
    inputs.drivetrain.xGravityG = this.xGravityStatusSignal.getValueAsDouble();
    inputs.drivetrain.yGravityG = this.yGravityStatusSignal.getValueAsDouble();
    inputs.drivetrain.zGravityG = this.zGravityStatusSignal.getValueAsDouble();
    inputs.drivetrain.xLinearAccelG = inputs.drivetrain.xAccelG - inputs.drivetrain.xGravityG;
    inputs.drivetrain.yLinearAccelG = inputs.drivetrain.yAccelG - inputs.drivetrain.yGravityG;
    inputs.drivetrain.zLinearAccelG = inputs.drivetrain.zAccelG - inputs.drivetrain.zGravityG;

    inputs.drivetrain.systemCoreAccelX = this.systemCoreIMU.getAccelX();
    inputs.drivetrain.systemCoreAccelY = this.systemCoreIMU.getAccelY();
    inputs.drivetrain.systemCoreAccelZ = this.systemCoreIMU.getAccelZ();

    inputs.drivetrain.customPose = state.Pose;

    inputs.drivetrain.odometryPeriod = state.OdometryPeriod;
    inputs.drivetrain.successfulDAQs = state.SuccessfulDaqs;
    inputs.drivetrain.failedDAQs = state.FailedDaqs;

    // unlock in a finally block, so that an exception can't leave CTRE's odometry thread waiting
    // for the lock forever
    this.odometryLock.lock();
    try {
      inputs.drivetrain.odometryTimestamps = drain(this.timestampQueue);

      inputs.drivetrain.odometryYawPositions = drainRotations(this.rawHeadingQueue);

      inputs.drivetrain.odometryContinuousYawDeg = drain(this.continuousGyroYawQueue);

      for (int i = 0; i < this.getModules().length; i++) {
        inputs.swerve[i].odometryDrivePositionsMeters = drain(this.drivePositionQueues.get(i));
        inputs.swerve[i].odometryTurnPositions = drainRotations(this.steerPositionQueues.get(i));
      }

      // read under the lock; the counter is incremented from CTRE's odometry thread
      inputs.drivetrain.droppedOdometrySamples = this.droppedOdometrySampleCount;
    } finally {
      this.odometryLock.unlock();
    }

    // update tunables
    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          for (SwerveModule<TalonFX, TalonFX, CANcoder> swerveModule : this.getModules()) {
            Slot0Configs slot0 = new Slot0Configs();
            swerveModule.getDriveMotor().getConfigurator().refresh(slot0);
            slot0.kP = pid[0];
            slot0.kI = pid[1];
            slot0.kD = pid[2];
            slot0.kS = pid[3];
            slot0.kV = pid[4];
            swerveModule.getDriveMotor().getConfigurator().apply(slot0);
          }
        },
        driveKp,
        driveKi,
        driveKd,
        driveKs,
        driveKv);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          for (SwerveModule<TalonFX, TalonFX, CANcoder> swerveModule : this.getModules()) {
            Slot0Configs slot0 = new Slot0Configs();
            swerveModule.getSteerMotor().getConfigurator().refresh(slot0);
            slot0.kP = pid[0];
            slot0.kI = pid[1];
            slot0.kD = pid[2];
            swerveModule.getSteerMotor().getConfigurator().apply(slot0);
          }
        },
        steerKp,
        steerKi,
        steerKd);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> this.driveFacingAngleRequest.HeadingController.setPID(pid[0], pid[1], pid[2]),
        driveFacingAngleThetaKp,
        driveFacingAngleThetaKi,
        driveFacingAngleThetaKd);

    LoggedTunableNumber.ifChanged(
        hashCode(),
        limits -> applyDriveSupplyCurrentLimits(limits[0], limits[1], limits[2]),
        driveSupplyLimitAmps,
        driveSupplyLowerLimitAmps,
        driveSupplyLowerTimeSecs);

    // log the limits in use so that each log records the limits with which the robot ran
    inputs.drivetrain.driveSupplyLimitAmps = this.appliedDriveSupplyLimitAmps;
    inputs.drivetrain.driveSupplyLowerLimitAmps = this.appliedDriveSupplyLowerLimitAmps;
    inputs.drivetrain.driveSupplyLowerTimeSecs = this.appliedDriveSupplyLowerTimeSecs;
  }

  /**
   * Applies the specified supply current limits to all drive motors. Only the supply current limits
   * are changed; the drive motors' other current limits (e.g., the stator current limit based on
   * the slip current) are unchanged.
   *
   * @param supplyLimitAmps the supply current limit in amps
   * @param supplyLowerLimitAmps the supply current lower limit in amps, to which the supply current
   *     is limited after it has been limited to supplyLimitAmps for supplyLowerTimeSecs
   * @param supplyLowerTimeSecs the time in seconds after which the supply current is limited to
   *     supplyLowerLimitAmps
   */
  private void applyDriveSupplyCurrentLimits(
      double supplyLimitAmps, double supplyLowerLimitAmps, double supplyLowerTimeSecs) {
    boolean applied = true;
    for (SwerveModule<TalonFX, TalonFX, CANcoder> swerveModule : this.getModules()) {
      // refresh the current limits from the motor so that only the supply current limits change
      CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();
      if (!swerveModule.getDriveMotor().getConfigurator().refresh(currentLimits).isOK()) {
        applied = false;
        continue;
      }
      currentLimits.SupplyCurrentLimit = supplyLimitAmps;
      currentLimits.SupplyCurrentLowerLimit = supplyLowerLimitAmps;
      currentLimits.SupplyCurrentLowerTime = supplyLowerTimeSecs;
      applied &= swerveModule.getDriveMotor().getConfigurator().apply(currentLimits).isOK();
    }

    driveCurrentLimitsAlert.set(!applied);
    if (applied) {
      this.appliedDriveSupplyLimitAmps = supplyLimitAmps;
      this.appliedDriveSupplyLowerLimitAmps = supplyLowerLimitAmps;
      this.appliedDriveSupplyLowerTimeSecs = supplyLowerTimeSecs;
    }
  }

  @Override
  public void holdXStance() {
    this.targetChassisVelocities.vx = 0.0;
    this.targetChassisVelocities.vy = 0.0;
    this.targetChassisVelocities.omega = 0.0;

    this.setControl(this.brakeRequest);
  }

  @Override
  public void driveFieldRelative(
      double xVelocityMPS,
      double yVelocityMPS,
      double rotationalVelocityRadianPerSecond,
      boolean isOpenLoop) {

    this.targetChassisVelocities =
        new ChassisVelocities(xVelocityMPS, yVelocityMPS, rotationalVelocityRadianPerSecond)
            .toRobotRelative(RobotOdometry.getInstance().getEstimatedPose().getRotation())
            .discretize(Constants.LOOP_PERIOD_SECS);

    if (isOpenLoop) {
      this.setControl(
          this.driveFieldCentricRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocityX(xVelocityMPS)
              .withVelocityY(yVelocityMPS)
              .withRotationalRate(rotationalVelocityRadianPerSecond));
    } else {
      this.setControl(
          this.driveFieldCentricRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocityX(xVelocityMPS)
              .withVelocityY(yVelocityMPS)
              .withRotationalRate(rotationalVelocityRadianPerSecond));
    }
  }

  @Override
  public void driveFieldRelativeFacingAngle(
      double xVelocityMPS, double yVelocityMPS, Rotation2d targetDirection, boolean isOpenLoop) {

    this.targetChassisVelocities =
        new ChassisVelocities(xVelocityMPS, yVelocityMPS, 0.0)
            .toRobotRelative(RobotOdometry.getInstance().getEstimatedPose().getRotation())
            .discretize(Constants.LOOP_PERIOD_SECS);

    if (isOpenLoop) {
      this.setControl(
          this.driveFacingAngleRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocityX(xVelocityMPS)
              .withVelocityY(yVelocityMPS)
              .withTargetDirection(targetDirection));
    } else {
      this.setControl(
          this.driveFacingAngleRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocityX(xVelocityMPS)
              .withVelocityY(yVelocityMPS)
              .withTargetDirection(targetDirection));
    }
  }

  @Override
  public void pointWheelsAt(Rotation2d targetDirection) {
    this.targetChassisVelocities.vx = 0.0;
    this.targetChassisVelocities.vy = 0.0;
    this.targetChassisVelocities.omega = 0.0;

    this.setControl(this.pointRequest.withModuleDirection(targetDirection));
  }

  @Override
  public void driveRobotRelative(
      double xVelocityMPS,
      double yVelocityMPS,
      double rotationalVelocityRadiansPerSecond,
      boolean isOpenLoop) {

    this.targetChassisVelocities =
        new ChassisVelocities(xVelocityMPS, yVelocityMPS, rotationalVelocityRadiansPerSecond)
            .discretize(Constants.LOOP_PERIOD_SECS);

    if (isOpenLoop) {
      this.setControl(
          this.driveRobotCentricRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocityX(xVelocityMPS)
              .withVelocityY(yVelocityMPS)
              .withRotationalRate(rotationalVelocityRadiansPerSecond));
    } else {
      this.setControl(
          this.driveRobotCentricRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocityX(xVelocityMPS)
              .withVelocityY(yVelocityMPS)
              .withRotationalRate(rotationalVelocityRadiansPerSecond));
    }
  }

  @Override
  public void applyRobotSpeeds(ChassisVelocities velocities, boolean isOpenLoop) {

    this.targetChassisVelocities = velocities.discretize(Constants.LOOP_PERIOD_SECS);

    if (isOpenLoop) {
      this.setControl(
          this.applyRobotVelocityWithoutFeedforwardsRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocity(this.targetChassisVelocities)
              .withCenterOfRotation(this.centerOfRotation));
    } else {
      this.setControl(
          this.applyRobotVelocityWithoutFeedforwardsRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocity(this.targetChassisVelocities)
              .withCenterOfRotation(this.centerOfRotation));
    }
  }

  @Override
  public void applyRobotSpeeds(
      ChassisVelocities speeds, Force[] forcesX, Force[] forcesY, boolean isOpenLoop) {

    this.targetChassisVelocities = speeds.discretize(Constants.LOOP_PERIOD_SECS);

    if (isOpenLoop) {
      this.setControl(
          this.applyRobotVelocityRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocity(this.targetChassisVelocities)
              .withWheelForceFeedforwardsX(forcesX)
              .withWheelForceFeedforwardsY(forcesY)
              .withCenterOfRotation(this.centerOfRotation));
    } else {
      this.setControl(
          this.applyRobotVelocityRequest
              .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
              .withSteerRequestType(SwerveModule.SteerRequestType.MotionMagicExpo)
              .withVelocity(this.targetChassisVelocities)
              .withWheelForceFeedforwardsX(forcesX)
              .withWheelForceFeedforwardsY(forcesY)
              .withCenterOfRotation(this.centerOfRotation));
    }
  }

  @Override
  public void setDriveCurrent(double currentAmps) {
    for (SwerveModule<TalonFX, TalonFX, CANcoder> swerveModule : this.getModules()) {
      TalonFX driveMotor = swerveModule.getDriveMotor();
      driveMotor.setControl(driveCurrentRequest.withOutput(currentAmps));
    }
  }

  @Override
  public void applySysIdCharacterization(SysIDCharacterizationMode mode, double value) {
    switch (mode) {
      case TRANSLATION_VOLTS:
        this.setControl(this.translationCharacterizationVolts.withVoltage(value));
        break;
      case TRANSLATION_CURRENT:
        this.setControl(this.translationCharacterizationCurrent.withTorqueCurrent(value));
        break;
      case STEER_VOLTS:
        this.setControl(this.steerCharacterizationVolts.withVoltage(value));
        break;
      case STEER_CURRENT:
        this.setControl(this.steerCharacterizationCurrent.withTorqueCurrent(value));
        break;
      case ROTATION_VOLTS:
        this.setControl(this.rotationCharacterization.withRotationalRate(value));
        break;
      default:
        break;
    }
  }

  @Override
  public void setCenterOfRotation(Translation2d centerOfRotation) {
    this.centerOfRotation = centerOfRotation;
  }

  @Override
  public void setBrakeMode(boolean enableDrive, boolean enableSteer) {
    // Change the neutral mode configuration in a separate thread since changing the configuration
    // of a CTRE device may take a significant amount of time (~200 ms).
    brakeModeExecutor.execute(() -> {
      for (SwerveModule<TalonFX, TalonFX, CANcoder> swerveModule : this.getModules()) {
        swerveModule
            .getDriveMotor()
            .configNeutralMode(enableDrive ? NeutralModeValue.Brake : NeutralModeValue.Coast, 0.25);
        swerveModule
            .getSteerMotor()
            .configNeutralMode(enableSteer ? NeutralModeValue.Brake : NeutralModeValue.Coast, 0.25);
      }
    });
  }

  /**
   * Returns the average current of the swerve module drive motors in amps.
   *
   * @return the average current of the swerve module drive motors in amps
   */
  private double getAverageDriveCurrent(SwerveDrivetrainIOInputsCollection inputs) {
    double totalCurrent = 0.0;
    for (SwerveIOInputs swerveInputs : inputs.swerve) {
      totalCurrent += Math.abs(swerveInputs.driveSupplyCurrent);
    }
    return totalCurrent / inputs.swerve.length;
  }

  /**
   * Returns the specified module angle in rotations, coerced to [0, 0.5]. Angles half a rotation
   * apart are treated as equal since the module may run the drive motor backward instead of turning
   * to the opposite angle. Rotation2d.getRotations returns [-0.5, 0.5]; so, only negative values
   * need to be shifted.
   *
   * @param angle the module angle
   * @return the module angle in rotations, in the range [0, 0.5]
   */
  private static double toHalfRotation(Rotation2d angle) {
    double rotations = angle.getRotations();
    return rotations < 0.0 ? rotations + 0.5 : rotations;
  }

  private static ClosedLoopOutputType getSteerClosedLoopOutputType() {
    if (RobotConfig.getInstance().getSwerveSteerControlMode()
        == RobotConfig.SWERVE_CONTROL_MODE.TORQUE_CURRENT_FOC) {
      return ClosedLoopOutputType.TorqueCurrentFOC;
    } else {
      return ClosedLoopOutputType.Voltage;
    }
  }

  private static ClosedLoopOutputType getDriveClosedLoopOutputType() {
    if (RobotConfig.getInstance().getSwerveDriveControlMode()
        == RobotConfig.SWERVE_CONTROL_MODE.TORQUE_CURRENT_FOC) {
      return ClosedLoopOutputType.TorqueCurrentFOC;
    } else {
      return ClosedLoopOutputType.Voltage;
    }
  }

  @SuppressWarnings("resource")
  private void startSimThread() {
    lastSimTime = Utils.getCurrentTimeSeconds();

    /* Run simulation at a faster rate so PID gains behave more reasonably */
    Notifier simNotifier =
        new Notifier(() -> {
          final double currentTime = Utils.getCurrentTimeSeconds();
          double deltaTime = currentTime - lastSimTime;
          lastSimTime = currentTime;

          /* use the measured time delta, get battery voltage from WPILib */
          updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
    simNotifier.startPeriodic(SIM_LOOP_PERIOD);
  }
}
