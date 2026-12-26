package first.robot.subsystems.shooter;

import static first.robot.subsystems.shooter.ShooterConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.ProximityParamsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.UpdateModeValue;
import first.lib.RobotConfig;
import first.lib.phoenix6.Phoenix6Util;
import first.lib.sim.FlywheelSystemSim;
import first.lib.subsystem.FaultReporter;
import first.lib.util.LoggedTunableNumber;
import first.robot.Constants;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

public class ShooterIOTalonFX implements ShooterIO {

  // We usually use VelocityTorqueCurrentFOC to control the velocity of a wheel.
  private VelocityTorqueCurrentFOC shootMotorTopVelocityRequest;
  private VelocityTorqueCurrentFOC shootMotorBottomVelocityRequest;
  private TorqueCurrentFOC shootMotorTopCurrentRequest;
  private TorqueCurrentFOC shootMotorBottomCurrentRequest;

  private StatusSignal<Current> shootMotorTopStatorCurrentStatusSignal;
  private StatusSignal<Current> shootMotorBottomStatorCurrentStatusSignal;
  private StatusSignal<Current> shootMotorTopSupplyCurrentStatusSignal;
  private StatusSignal<Current> shootMotorBottomSupplyCurrentStatusSignal;
  private StatusSignal<AngularVelocity> shootMotorTopVelocityStatusSignal;
  private StatusSignal<AngularVelocity> shootMotorBottomVelocityStatusSignal;
  private StatusSignal<Temperature> shootMotorTopTemperatureStatusSignal;
  private StatusSignal<Temperature> shootMotorBottomTemperatureStatusSignal;
  private StatusSignal<Voltage> shootMotorTopVoltageStatusSignal;
  private StatusSignal<Voltage> shootMotorBottomVoltageStatusSignal;
  private StatusSignal<Distance> gamePieceDistanceStatusSignal;
  private StatusSignal<Double> gamePieceSignalStrengthStatusSignal;
  private StatusSignal<Boolean> gamePieceDetectedStatusSignal;

  private double shootTopMotorReferenceVelocityRPS = 0.0;
  private double shootBottomMotorReferenceVelocityRPS = 0.0;

  private final Debouncer topMotorConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer bottomMotorConnectedDebouncer = new Debouncer(0.5);
  private final Debouncer gamePieceSensorConnectedDebouncer = new Debouncer(0.5);

  private FlywheelSystemSim shootMotorTopSim;
  private FlywheelSystemSim shootMotorBottomSim;

  private Alert topMotorConfigAlert =
      new Alert(
          "topMotorConfigApplication",
          "Failed to apply configuration for shooter top motor.",
          Alert.Level.HIGH);
  private Alert bottomMotorConfigAlert =
      new Alert(
          "bottomMotorConfigApplication",
          "Failed to apply configuration for shooter bottom motor.",
          Alert.Level.HIGH);
  private Alert gamePieceDetectorConfigAlert =
      new Alert(
          "gamePieceDetectorConfigApplication",
          "Failed to apply configuration for shooter game piece detector.",
          Alert.Level.HIGH);

  // The following enables tuning of the PID and feedforward values for the arm by changing values
  // via AdvantageScope and not needing to change values in code, compile, and re-deploy.
  private final LoggedTunableNumber shootMotorTopKP =
      new LoggedTunableNumber("Shooter/Top kP", ShooterConstants.TOP_SHOOT_KP);
  private final LoggedTunableNumber shootMotorTopKI =
      new LoggedTunableNumber("Shooter/Top kI", ShooterConstants.TOP_SHOOT_KI);
  private final LoggedTunableNumber shootMotorTopKD =
      new LoggedTunableNumber("Shooter/Top kD", ShooterConstants.TOP_SHOOT_KD);
  private final LoggedTunableNumber shootMotorTopKS =
      new LoggedTunableNumber("Shooter/Top kS", ShooterConstants.TOP_SHOOT_KS);
  private final LoggedTunableNumber shootMotorBottomKP =
      new LoggedTunableNumber("Shooter/Bottom kP", ShooterConstants.BOTTOM_SHOOT_KP);
  private final LoggedTunableNumber shootMotorBottomKI =
      new LoggedTunableNumber("Shooter/Bottom kI", ShooterConstants.BOTTOM_SHOOT_KI);
  private final LoggedTunableNumber shootMotorBottomKD =
      new LoggedTunableNumber("Shooter/Bottom kD", ShooterConstants.BOTTOM_SHOOT_KD);
  private final LoggedTunableNumber shootMotorBottomKS =
      new LoggedTunableNumber("Shooter/Bottom kS", ShooterConstants.BOTTOM_SHOOT_KS);
  private final LoggedTunableNumber detectorMinSignalStrength =
      new LoggedTunableNumber(
          "Shooter/Min Signal Strength", ShooterConstants.DETECTOR_MIN_SIGNAL_STRENGTH);
  private final LoggedTunableNumber detectorProximityThreshold =
      new LoggedTunableNumber(
          "Shooter/Proximity Threshold", ShooterConstants.DETECTOR_PROXIMITY_THRESHOLD);

  // It is a bit more challenging to simulate a CANrange sensor compared to a DIO sensor. Using a
  // Tunable to simulate the distance to a game piece, requires that TUNING is set to true.
  private final LoggedTunableNumber simDetectorDistance =
      new LoggedTunableNumber("Shooter/Sim Detector Distance (m)", 1.0);

  private TalonFX shootMotorTop;
  private TalonFX shootMotorBottom;
  private CANrange gamePieceDetector;

  public ShooterIOTalonFX() {
    shootMotorTop = new TalonFX(TOP_SHOOTER_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    shootMotorBottom = new TalonFX(BOTTOM_SHOOTER_MOTOR_ID, RobotConfig.getInstance().getCANBus());
    gamePieceDetector = new CANrange(GAME_PIECE_SENSOR_ID, RobotConfig.getInstance().getCANBus());

    shootMotorTopVelocityRequest = new VelocityTorqueCurrentFOC(0);
    shootMotorBottomVelocityRequest = new VelocityTorqueCurrentFOC(0);
    shootMotorTopCurrentRequest = new TorqueCurrentFOC(0);
    shootMotorBottomCurrentRequest = new TorqueCurrentFOC(0);

    shootMotorTopVelocityStatusSignal = shootMotorTop.getVelocity();
    shootMotorBottomVelocityStatusSignal = shootMotorBottom.getVelocity();
    shootMotorTopStatorCurrentStatusSignal = shootMotorTop.getStatorCurrent();
    shootMotorBottomStatorCurrentStatusSignal = shootMotorBottom.getStatorCurrent();
    shootMotorTopSupplyCurrentStatusSignal = shootMotorTop.getSupplyCurrent();
    shootMotorBottomSupplyCurrentStatusSignal = shootMotorBottom.getSupplyCurrent();
    shootMotorTopTemperatureStatusSignal = shootMotorTop.getDeviceTemp();
    shootMotorBottomTemperatureStatusSignal = shootMotorBottom.getDeviceTemp();
    shootMotorTopVoltageStatusSignal = shootMotorTop.getMotorVoltage();
    shootMotorBottomVoltageStatusSignal = shootMotorBottom.getMotorVoltage();

    gamePieceDistanceStatusSignal = gamePieceDetector.getDistance();
    gamePieceSignalStrengthStatusSignal = gamePieceDetector.getSignalStrength();
    gamePieceDetectedStatusSignal = gamePieceDetector.getIsDetected();

    // To improve performance, subsystems register all their signals with Phoenix6Util. All signals
    // on the entire CAN bus will be refreshed at the same time by Phoenix6Util; so, there is no
    // need to refresh any StatusSignals in this class. Registering the signals also exempts them
    // from CAN bus utilization optimization, which slows every other signal to 4 Hz.
    Phoenix6Util.registerSignals(
        shootMotorTop.getNetwork(),
        shootMotorTopVelocityStatusSignal,
        shootMotorBottomVelocityStatusSignal,
        shootMotorTopStatorCurrentStatusSignal,
        shootMotorBottomStatorCurrentStatusSignal,
        shootMotorTopSupplyCurrentStatusSignal,
        shootMotorBottomSupplyCurrentStatusSignal,
        shootMotorTopTemperatureStatusSignal,
        shootMotorBottomTemperatureStatusSignal,
        shootMotorTopVoltageStatusSignal,
        shootMotorBottomVoltageStatusSignal,
        gamePieceDetectedStatusSignal);

    // In tuning mode, updateInputs reads the closed-loop reference and error, and the SysId
    // routines need each motor's position, velocity, and torque current in the hoot log; exempt
    // those not registered above. The closed-loop signals' frequencies can be set here, before a
    // velocity control request: the update frequency is set for the frame that contains a signal,
    // and one frame carries both the position and velocity variants of the reference and error.
    if (Constants.TUNING_MODE) {
      // the game piece's distance and the signal's strength are only logged when tuning
      Phoenix6Util.registerSignals(
          gamePieceDetector.getNetwork(),
          gamePieceDistanceStatusSignal,
          gamePieceSignalStrengthStatusSignal);
      for (TalonFX motor : new TalonFX[] {shootMotorTop, shootMotorBottom}) {
        Phoenix6Util.exemptFromOptimization(
            motor.getClosedLoopReference(),
            motor.getClosedLoopError(),
            motor.getPosition(),
            motor.getTorqueCurrent());
      }
    }

    configShootMotor(shootMotorTop, SHOOT_TOP_INVERTED, true, topMotorConfigAlert);
    configShootMotor(shootMotorBottom, SHOOT_BOTTOM_INVERTED, false, bottomMotorConfigAlert);
    configGamePieceDetector(gamePieceDetector, gamePieceDetectorConfigAlert);

    // Create a simulation objects for the shooter. The specific parameters for the simulation
    // are determined based on the tuned gains (in amps, since the shooter motors are controlled
    // with
    // TorqueCurrentFOC) and the mechanical design of the shooter. The shooter's kV is zero.
    this.shootMotorBottomSim =
        new FlywheelSystemSim(
            BOTTOM_SHOOT_KS,
            0.0,
            SHOOT_WHEELS_MOMENT_OF_INERTIA,
            DCMotor.getKrakenX60Foc(1),
            SHOOT_MOTORS_GEAR_RATIO,
            shootMotorBottom);
    this.shootMotorTopSim =
        new FlywheelSystemSim(
            TOP_SHOOT_KS,
            0.0,
            SHOOT_WHEELS_MOMENT_OF_INERTIA,
            DCMotor.getKrakenX60Foc(1),
            SHOOT_MOTORS_GEAR_RATIO,
            shootMotorTop);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    // Determine if the motors for the shooter are still connected (i.e., reachable on the CAN bus).
    // We do this by verifying that none of the status signals for the device report an error.
    inputs.shootMotorTopConnected =
        topMotorConnectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(
                shootMotorTopVelocityStatusSignal,
                shootMotorTopStatorCurrentStatusSignal,
                shootMotorTopSupplyCurrentStatusSignal,
                shootMotorTopTemperatureStatusSignal,
                shootMotorTopVoltageStatusSignal));
    inputs.shootMotorBottomConnected =
        bottomMotorConnectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(
                shootMotorBottomVelocityStatusSignal,
                shootMotorBottomStatorCurrentStatusSignal,
                shootMotorBottomSupplyCurrentStatusSignal,
                shootMotorBottomTemperatureStatusSignal,
                shootMotorBottomVoltageStatusSignal));
    // the detection signal is the only one of the sensor's signals that is refreshed outside of
    // tuning mode
    inputs.sensorConnected =
        gamePieceSensorConnectedDebouncer.calculate(
            BaseStatusSignal.isAllGood(gamePieceDetectedStatusSignal));

    // Updates Top Shooter Motor Inputs
    inputs.shootMotorTopStatorCurrent = shootMotorTopStatorCurrentStatusSignal.getValueAsDouble();
    inputs.shootMotorTopSupplyCurrent = shootMotorTopSupplyCurrentStatusSignal.getValueAsDouble();
    inputs.shootMotorTopVelocityRPS = shootMotorTopVelocityStatusSignal.getValueAsDouble();
    inputs.shootMotorTopTemperature = shootMotorTopTemperatureStatusSignal.getValueAsDouble();
    inputs.shootMotorTopVoltage = shootMotorTopVoltageStatusSignal.getValueAsDouble();
    inputs.shootMotorTopReferenceVelocityRPS = this.shootTopMotorReferenceVelocityRPS;

    // Updates Bottom Shooter Motor Inputs
    inputs.shootMotorBottomStatorCurrent =
        shootMotorBottomStatorCurrentStatusSignal.getValueAsDouble();
    inputs.shootMotorBottomSupplyCurrent =
        shootMotorBottomSupplyCurrentStatusSignal.getValueAsDouble();
    inputs.shootMotorBottomVelocityRPS = shootMotorBottomVelocityStatusSignal.getValueAsDouble();
    inputs.shootMotorBottomTemperature = shootMotorBottomTemperatureStatusSignal.getValueAsDouble();
    inputs.shootMotorBottomVoltage = shootMotorBottomVoltageStatusSignal.getValueAsDouble();
    inputs.shootMotorBottomReferenceVelocityRPS = this.shootBottomMotorReferenceVelocityRPS;

    // Update Game Piece Detection Inputs
    inputs.hasGamePiece = gamePieceDetectedStatusSignal.getValue();

    // Retrieve the closed loop reference status signals directly from the motor in this method
    // instead of retrieving in advance because the status signal returned depends on the current
    // control mode. To eliminate the performance hit, only retrieve the closed loop reference
    // signals if the tuning mode is enabled. It is critical that these input values are only used
    // for tuning and not used elsewhere in the subsystem. For example, the
    // shootMotorTopReferenceVelocityRPS property should be used throughout the subsystem since it
    // will always be populated.
    if (Constants.TUNING_MODE) {
      inputs.shootMotorTopClosedLoopReferenceVelocityRPS =
          shootMotorTop.getClosedLoopReference().getValueAsDouble();
      inputs.shootMotorTopClosedLoopErrorVelocityRPS =
          shootMotorTop.getClosedLoopError().getValueAsDouble();
      inputs.shootMotorBottomClosedLoopReferenceVelocityRPS =
          shootMotorBottom.getClosedLoopReference().getValueAsDouble();
      inputs.shootMotorBottomClosedLoopErrorVelocityRPS =
          shootMotorBottom.getClosedLoopError().getValueAsDouble();
      inputs.distanceToGamePieceMeters = gamePieceDistanceStatusSignal.getValueAsDouble();
      inputs.signalStrength = gamePieceSignalStrengthStatusSignal.getValue();
    }

    // In order for a tunable to be useful, there must be code that checks if its value has changed.
    // When a subsystem has multiple tunables that are related, the ifChanged method is a convenient
    // to check and apply changes from multiple tunables at once.
    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          Slot0Configs config = new Slot0Configs();
          this.shootMotorTop.getConfigurator().refresh(config);
          config.kP = pid[0];
          config.kI = pid[1];
          config.kD = pid[2];
          config.kS = pid[3];

          this.shootMotorTop.getConfigurator().apply(config);
        },
        shootMotorTopKP,
        shootMotorTopKI,
        shootMotorTopKD,
        shootMotorTopKS);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        pid -> {
          Slot0Configs config = new Slot0Configs();
          this.shootMotorBottom.getConfigurator().refresh(config);
          config.kP = pid[0];
          config.kI = pid[1];
          config.kD = pid[2];
          config.kS = pid[3];

          this.shootMotorBottom.getConfigurator().apply(config);
        },
        shootMotorBottomKP,
        shootMotorBottomKI,
        shootMotorBottomKD,
        shootMotorBottomKS);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        detectorConfig -> {
          ProximityParamsConfigs config = new ProximityParamsConfigs();
          this.gamePieceDetector.getConfigurator().refresh(config);
          config.MinSignalStrengthForValidMeasurement = detectorConfig[0];
          config.ProximityThreshold = detectorConfig[1];

          this.gamePieceDetector.getConfigurator().apply(config);
        },
        detectorMinSignalStrength,
        detectorProximityThreshold);

    // The last step in the updateInputs method is to update the simulation.
    if (Constants.getMode() == Constants.Mode.SIM) {
      this.shootMotorBottomSim.updateSim();
      this.shootMotorTopSim.updateSim();
      this.gamePieceDetector.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
      this.gamePieceDetector.getSimState().setDistance(simDetectorDistance.get());
    }
  }

  @Override
  public void setShooterWheelTopVelocityRPS(double velocityRPS) {
    shootMotorTop.setControl(shootMotorTopVelocityRequest.withVelocity(velocityRPS));

    // To improve performance, we store the reference velocity as an instance variable to avoid
    // having to retrieve the status signal object from the device in the updateInputs method.
    this.shootTopMotorReferenceVelocityRPS = velocityRPS;
  }

  // While we cannot use subtypes of Measure in the inputs class due to logging limitations, we do
  // strive to use them (e.g., AngularVelocity) throughout the rest of the code to mitigate bugs due
  // to unit mismatches.
  @Override
  public void setShooterWheelBottomVelocityRPS(double velocityRPS) {
    shootMotorBottom.setControl(shootMotorBottomVelocityRequest.withVelocity(velocityRPS));

    // To improve performance, we store the reference velocity as an instance variable to avoid
    // having to retrieve the status signal object from the device in the updateInputs method.
    this.shootBottomMotorReferenceVelocityRPS = velocityRPS;
  }

  @Override
  public void setShooterWheelTopCurrent(double amps) {
    shootMotorTop.setControl(shootMotorTopCurrentRequest.withOutput(amps));
  }

  @Override
  public void setShooterWheelBottomCurrent(double amps) {
    shootMotorBottom.setControl(shootMotorBottomCurrentRequest.withOutput(amps));
  }

  private void configShootMotor(
      TalonFX shootMotor, boolean isInverted, boolean isTopMotor, Alert configAlert) {

    TalonFXConfiguration shootMotorsConfig = new TalonFXConfiguration();

    double peakCurrentLimit =
        isTopMotor
            ? ShooterConstants.SHOOT_MOTOR_TOP_PEAK_CURRENT_LIMIT
            : ShooterConstants.SHOOT_MOTOR_BOTTOM_PEAK_CURRENT_LIMIT;
    double continuousCurrentLimit =
        isTopMotor
            ? ShooterConstants.SHOOT_MOTOR_TOP_CONTINUOUS_CURRENT_LIMIT
            : ShooterConstants.SHOOT_MOTOR_BOTTOM_CONTINUOUS_CURRENT_LIMIT;
    double peakCurrentDuration =
        isTopMotor
            ? ShooterConstants.SHOOT_MOTOR_TOP_PEAK_CURRENT_DURATION
            : ShooterConstants.SHOOT_MOTOR_BOTTOM_PEAK_CURRENT_DURATION;

    shootMotorsConfig.TorqueCurrent.PeakForwardTorqueCurrent = peakCurrentLimit;
    shootMotorsConfig.TorqueCurrent.PeakReverseTorqueCurrent = -peakCurrentLimit;

    // the stator current limit applies to torque current control in addition to the peak torque
    // currents; the supply current limit limits the current drawn from the battery
    shootMotorsConfig.CurrentLimits.SupplyCurrentLimit = peakCurrentLimit;
    shootMotorsConfig.CurrentLimits.SupplyCurrentLowerLimit = continuousCurrentLimit;
    shootMotorsConfig.CurrentLimits.SupplyCurrentLowerTime = peakCurrentDuration;
    shootMotorsConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    shootMotorsConfig.CurrentLimits.StatorCurrentLimit = peakCurrentLimit;
    shootMotorsConfig.CurrentLimits.StatorCurrentLimitEnable = true;

    if (isTopMotor) {
      shootMotorsConfig.Slot0.kP = shootMotorTopKP.get();
      shootMotorsConfig.Slot0.kI = shootMotorTopKI.get();
      shootMotorsConfig.Slot0.kD = shootMotorTopKD.get();
      shootMotorsConfig.Slot0.kS = shootMotorTopKS.get();
    } else {
      shootMotorsConfig.Slot0.kP = shootMotorBottomKP.get();
      shootMotorsConfig.Slot0.kI = shootMotorBottomKI.get();
      shootMotorsConfig.Slot0.kD = shootMotorBottomKD.get();
      shootMotorsConfig.Slot0.kS = shootMotorBottomKS.get();
    }

    shootMotorsConfig.Feedback.SensorToMechanismRatio = ShooterConstants.SHOOT_MOTORS_GEAR_RATIO;

    shootMotorsConfig.MotorOutput.Inverted =
        isInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    shootMotorsConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    // It is critical that devices are successfully configured. The applyAndCheckConfiguration
    // method will apply the configuration, read back the configuration, and ensure that it is
    // correct. If not, it will reattempt five times and eventually, generate an alert.
    Phoenix6Util.applyAndCheckConfiguration(shootMotor, shootMotorsConfig, configAlert);

    // A subsystem needs to register each device with FaultReporter. FaultReporter will check
    // devices for faults periodically when the robot is disabled and generate alerts if any faults
    // are found.
    FaultReporter.getInstance()
        .registerHardware(SUBSYSTEM_NAME, isTopMotor ? "TopMotor" : "BottomMotor", shootMotor);
  }

  private void configGamePieceDetector(CANrange detector, Alert configAlert) {
    CANrangeConfiguration config = new CANrangeConfiguration();

    // if CANrange has a signal strength of at least 2000, it is a valid measurement
    config.ProximityParams.MinSignalStrengthForValidMeasurement = detectorMinSignalStrength.get();

    // if CANrange detects an object within 0.1 meters, it will trigger the "isDetected" signal
    config.ProximityParams.ProximityThreshold = detectorProximityThreshold.get();

    // make the CANrange update as fast as possible at 100 Hz. This requires short-range mode
    config.ToFParams.UpdateMode = UpdateModeValue.ShortRange100Hz;

    // It is critical that devices are successfully configured. The applyAndCheckConfiguration
    // method will apply the configuration, read back the configuration, and ensure that it is
    // correct. If not, it will reattempt five times and eventually, generate an alert.
    Phoenix6Util.applyAndCheckConfiguration(detector, config, configAlert);

    // A subsystem needs to register each device with FaultReporter. FaultReporter will check
    // devices for faults periodically when the robot is disabled and generate alerts if any faults
    // are found.
    FaultReporter.getInstance().registerHardware(SUBSYSTEM_NAME, "GamePieceDetector", detector);
  }
}
