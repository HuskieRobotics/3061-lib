// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.lib.RobotConfig;
import first.lib.RobotConfig.CameraConfig;
import first.lib.bfg.BFG;
import first.lib.differential_drivetrain.DifferentialDrivetrain;
import first.lib.differential_drivetrain.DifferentialDrivetrainIOXRP;
import first.lib.energy.EnergyMonitor;
import first.lib.leds.LEDs;
import first.lib.swerve_drivetrain.SwerveDrivetrain;
import first.lib.swerve_drivetrain.SwerveDrivetrainIO;
import first.lib.swerve_drivetrain.SwerveDrivetrainIOCTRE;
import first.lib.util.FieldConstants;
import first.lib.vision.Vision;
import first.lib.vision.VisionIO;
import first.lib.vision.VisionIONorthstar;
import first.lib.vision.VisionIONorthstarSim;
import first.lib.vision.VisionIOPhotonVision;
import first.robot.Constants.Mode;
import first.robot.commands.ArmCommandFactory;
import first.robot.commands.AutonomousCommandsFactory;
import first.robot.commands.CrossSubsystemsCommandsFactory;
import first.robot.commands.DifferentialDrivetrainCommandFactory;
import first.robot.commands.ElevatorCommandsFactory;
import first.robot.commands.SwerveDrivetrainCommandFactory;
import first.robot.configs.DefaultRobotConfig;
import first.robot.configs.NewPracticeRobotConfig;
import first.robot.configs.NorthstarTestPlatformConfig;
import first.robot.configs.PracticeBoardConfig;
import first.robot.configs.SavannaRobotConfig;
import first.robot.configs.VisionTestPlatformConfig;
import first.robot.configs.XRPRobotConfig;
import first.robot.operator_interface.OISelector;
import first.robot.operator_interface.OperatorInterface;
import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.arm.ArmIO;
import first.robot.subsystems.arm.ArmIOXRP;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorIO;
import first.robot.subsystems.manipulator.Manipulator;
import first.robot.subsystems.manipulator.ManipulatorIO;
import first.robot.subsystems.shooter.Shooter;
import first.robot.subsystems.shooter.ShooterIO;
import first.robot.visualizations.RobotVisualization;
import java.util.Optional;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.util.Alert;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  private OperatorInterface oi = new OperatorInterface() {};
  private RobotConfig config;
  private SwerveDrivetrain swerveDrivetrain;
  private DifferentialDrivetrain differentialDrivetrain;
  private Alliance lastAlliance = Field2d.getInstance().getAlliance();
  private Vision vision;
  private Arm arm;
  private Elevator elevator;
  private Manipulator manipulator;
  private Shooter shooter;
  private RobotVisualization visualization;

  private final LoggedNetworkNumber endgameAlert1 =
      new LoggedNetworkNumber("/Tuning/Endgame Alert #1", 20.0);
  private final LoggedNetworkNumber endgameAlert2 =
      new LoggedNetworkNumber("/Tuning/Endgame Alert #2", 10.0);

  private Alert tuningAlert = new Alert("tuningMode", "Tuning mode enabled", Alert.Level.LOW);

  /**
   * Create the container for the robot. Contains subsystems, operator interface (OI) devices, and
   * commands.
   */
  public RobotContainer() {
    /*
     * IMPORTANT: The RobotConfig subclass object *must* be created before any other objects
     * that use it directly or indirectly. If this isn't done, a null pointer exception will result.
     */
    createRobotConfig();

    // create the BFG before any other subsystems so that its periodic method is invoked first and
    // other subsystems have the current loop's battery data
    BFG.getInstance();

    // create the energy monitor after the BFG, since it uses the BFG's current, and before any
    // other subsystems, since they register their motors with it
    EnergyMonitor.getInstance();

    constructField();

    // create real, simulated, or replay subsystems based on the mode and robot specified
    if (Constants.getMode() != Mode.REPLAY) {

      switch (Constants.getRobot()) {
        case ROBOT_DEFAULT, ROBOT_COMPETITION:
          {
            createCTRESubsystems();
            break;
          }
        case ROBOT_PRACTICE:
          {
            createCTREPracticeBotSubsystems();
            break;
          }
        case ROBOT_SIMBOT:
          {
            createCTRESimSubsystems();
            break;
          }
        case ROBOT_PRACTICE_BOARD:
          {
            createPracticeBoardSubsystems();
            break;
          }
        case ROBOT_VISION_TEST_PLATFORM:
          {
            createVisionTestPlatformSubsystems();
            break;
          }
        case ROBOT_NORTHSTAR_TEST_PLATFORM:
          {
            createNorthstarTestPlatformSubsystems();
            break;
          }
        case ROBOT_XRP:
          {
            createXRPSubsystems();
            break;
          }
        default:
          break;
      }

    } else {
      swerveDrivetrain = new SwerveDrivetrain(new SwerveDrivetrainIO() {});

      CameraConfig[] cameraConfigs = config.getCameraConfigs();
      VisionIO[] visionIOs = new VisionIO[cameraConfigs.length];
      for (int i = 0; i < visionIOs.length; i++) {
        visionIOs[i] = new VisionIO() {};
      }
      vision = new Vision(visionIOs);

      // FIXME: initialize other subsystems
      arm = new Arm(new ArmIO() {});
      elevator = new Elevator(new ElevatorIO() {});
      manipulator = new Manipulator(new ManipulatorIO() {});
      shooter = new Shooter(new ShooterIO() {});
      visualization = new RobotVisualization(elevator);
    }

    // the field's zones are where the drivetrain estimates the robot to be
    if (swerveDrivetrain != null) {
      FieldZones.getInstance().setPoseSupplier(swerveDrivetrain::getPose);
    }

    updateOI();

    // register autonomous commands
    if (RobotConfig.getInstance().getDrivetrainType() == RobotConfig.DRIVETRAIN_TYPE.DIFFERENTIAL) {
      AutonomousCommandsFactory.getInstance().configureAutoCommands(differentialDrivetrain);
    } else if (RobotConfig.getInstance().getDrivetrainType()
        == RobotConfig.DRIVETRAIN_TYPE.SWERVE) {
      AutonomousCommandsFactory.getInstance().configureAutoCommands(swerveDrivetrain);
    }

    // Alert when tuning
    if (Constants.TUNING_MODE) {
      this.tuningAlert.set(true);
    }
  }

  /**
   * The RobotConfig subclass object *must* be created before any other objects that use it directly
   * or indirectly. If this isn't done, a null pointer exception will result.
   */
  private void createRobotConfig() {
    switch (Constants.getRobot()) {
      case ROBOT_DEFAULT:
        config = new DefaultRobotConfig();
        break;
      case ROBOT_PRACTICE:
        config = new NewPracticeRobotConfig();
        break;
      case ROBOT_COMPETITION, ROBOT_SIMBOT:
        config = new SavannaRobotConfig();
        break;
      case ROBOT_PRACTICE_BOARD:
        config = new PracticeBoardConfig();
        break;
      case ROBOT_VISION_TEST_PLATFORM:
        config = new VisionTestPlatformConfig();
        break;
      case ROBOT_NORTHSTAR_TEST_PLATFORM:
        config = new NorthstarTestPlatformConfig();
        break;
      case ROBOT_XRP:
        config = new XRPRobotConfig();
        break;
      default:
        break;
    }
  }

  private void createCTRESubsystems() {
    swerveDrivetrain = new SwerveDrivetrain(new SwerveDrivetrainIOCTRE());

    CameraConfig[] cameraConfigs = config.getCameraConfigs();
    VisionIO[] visionIOs = new VisionIO[cameraConfigs.length];
    for (int i = 0; i < visionIOs.length; i++) {
      visionIOs[i] = new VisionIONorthstar(FieldConstants.defaultAprilTagType, cameraConfigs[i]);
    }
    vision = new Vision(visionIOs);

    // FIXME: initialize other subsystems
    arm = new Arm(new ArmIO() {});
    elevator = new Elevator(new ElevatorIO() {});
    manipulator = new Manipulator(new ManipulatorIO() {});
    shooter = new Shooter(new ShooterIO() {});
    visualization = new RobotVisualization(elevator);
  }

  private void createCTREPracticeBotSubsystems() {
    swerveDrivetrain = new SwerveDrivetrain(new SwerveDrivetrainIOCTRE());

    CameraConfig[] cameraConfigs = config.getCameraConfigs();
    VisionIO[] visionIOs = new VisionIO[cameraConfigs.length];
    for (int i = 0; i < visionIOs.length; i++) {
      visionIOs[i] = new VisionIONorthstar(FieldConstants.defaultAprilTagType, cameraConfigs[i]);
    }
    vision = new Vision(visionIOs);

    // FIXME: initialize other subsystems
    arm = new Arm(new ArmIO() {});
    elevator = new Elevator(new ElevatorIO() {});
    manipulator = new Manipulator(new ManipulatorIO() {});
    shooter = new Shooter(new ShooterIO() {});
    visualization = new RobotVisualization(elevator);
  }

  private void createCTRESimSubsystems() {
    swerveDrivetrain = new SwerveDrivetrain(new SwerveDrivetrainIOCTRE());

    CameraConfig[] cameraConfigs = config.getCameraConfigs();
    VisionIO[] visionIOs = new VisionIO[cameraConfigs.length];
    for (int i = 0; i < visionIOs.length; i++) {
      // In simulation, the wheels never slip, so the pose from the wheels and the gyro alone is the
      // robot's true pose. The simulated cameras observe the true pose (with noise), and vision
      // corrects the estimated pose toward it, as on the robot. (For PhotonVision cameras, use
      // VisionIOPhotonVisionSim instead.) Northstar's simulated cameras draw their frames from the
      // true pose too, which the drivetrain logs as Drivetrain/OdometryPose.
      if (Constants.SIMULATE_WITH_NORTHSTAR) {
        visionIOs[i] = new VisionIONorthstar(FieldConstants.defaultAprilTagType, cameraConfigs[i]);
      } else {
        visionIOs[i] =
            new VisionIONorthstarSim(
                FieldConstants.defaultAprilTagType,
                cameraConfigs[i],
                swerveDrivetrain::getOdometryPose);
      }
    }
    vision = new Vision(visionIOs);

    // FIXME: initialize other subsystems
    arm = new Arm(new ArmIO() {});
    elevator = new Elevator(new ElevatorIO() {});
    manipulator = new Manipulator(new ManipulatorIO() {});
    shooter = new Shooter(new ShooterIO() {});
    visualization = new RobotVisualization(elevator);
  }

  private void createXRPSubsystems() {
    differentialDrivetrain = new DifferentialDrivetrain(new DifferentialDrivetrainIOXRP());
    vision = new Vision(new VisionIO[] {});

    arm = new Arm(new ArmIOXRP());
    elevator = new Elevator(new ElevatorIO() {});
    manipulator = new Manipulator(new ManipulatorIO() {});
    shooter = new Shooter(new ShooterIO() {});
    visualization = new RobotVisualization(elevator);
  }

  private void createPracticeBoardSubsystems() {
    // change the following to connect the subsystem being tested to actual hardware
    swerveDrivetrain = new SwerveDrivetrain(new SwerveDrivetrainIO() {});
    vision = new Vision(new VisionIO[] {});

    // FIXME: initialize other subsystems
    arm = new Arm(new ArmIO() {});
    elevator = new Elevator(new ElevatorIO() {});
    manipulator = new Manipulator(new ManipulatorIO() {});
    shooter = new Shooter(new ShooterIO() {});
    visualization = new RobotVisualization(elevator);
  }

  private void createVisionTestPlatformSubsystems() {
    // change the following to connect the subsystem being tested to actual hardware
    swerveDrivetrain = new SwerveDrivetrain(new SwerveDrivetrainIO() {});

    CameraConfig[] cameraConfigs = config.getCameraConfigs();
    VisionIO[] visionIOs = new VisionIO[cameraConfigs.length];
    for (int i = 0; i < visionIOs.length; i++) {
      visionIOs[i] =
          new VisionIOPhotonVision(
              cameraConfigs[i].id(), FieldConstants.defaultAprilTagType.getLayout());
    }
    vision = new Vision(visionIOs);

    // FIXME: initialize other subsystems
    arm = new Arm(new ArmIO() {});
    elevator = new Elevator(new ElevatorIO() {});
    manipulator = new Manipulator(new ManipulatorIO() {});
    shooter = new Shooter(new ShooterIO() {});
    visualization = new RobotVisualization(elevator);
  }

  private void createNorthstarTestPlatformSubsystems() {
    // change the following to connect the subsystem being tested to actual hardware
    swerveDrivetrain = new SwerveDrivetrain(new SwerveDrivetrainIO() {});

    CameraConfig[] cameraConfigs = config.getCameraConfigs();
    VisionIO[] visionIOs = new VisionIO[cameraConfigs.length];
    for (int i = 0; i < visionIOs.length; i++) {
      visionIOs[i] = new VisionIONorthstar(FieldConstants.defaultAprilTagType, cameraConfigs[i]);
    }
    vision = new Vision(visionIOs);

    // FIXME: initialize other subsystems
    arm = new Arm(new ArmIO() {});
    elevator = new Elevator(new ElevatorIO() {});
    manipulator = new Manipulator(new ManipulatorIO() {});
    shooter = new Shooter(new ShooterIO() {});
    visualization = new RobotVisualization(elevator);
  }

  /**
   * Creates the field from the defined regions and transition points from one region to its
   * neighbor. The field is used to generate paths.
   */
  private void constructField() {
    Field2d.getInstance().setRegions(new Region2d[] {});

    // FIXME: add this season's zones, for a blue-alliance robot, so that commands and subsystems
    // can ask whether the robot is in a zone and where the robot is during a match is logged (refer
    // to FieldZones). Add the zones that divide the field without overlapping first. For example:
    //
    // FieldZones zones = FieldZones.getInstance();
    // // a zone that belongs to an alliance: always the robot's own alliance zone
    // zones.addZone("AllianceZone", rectangle(-1.0, -1.0, 4.0, 9.0));
    // // a zone at both ends of the field: every region given is at the blue alliance's end, and
    // // each one is also flipped to the red alliance's end. So, this one Trench zone covers four
    // // trenches: the two given, on either side of the field at the blue alliance's end, and their
    // // flipped copies at the red alliance's end.
    // zones.addZoneAtBothEnds(
    //     "Trench", rectangle(3.0, 6.8, 6.0, 8.1), rectangle(3.0, -0.1, 6.0, 1.2));
    //
    // where rectangle(minX, minY, maxX, maxY) creates a Region2d from the rectangle's corners.
    // Then, for example, a subsystem can check FieldZones.getInstance().isInZone("Trench").
  }

  /**
   * This method scans for any changes to the connected operator interface (e.g., joysticks). If
   * anything changed, it creates a new OI object and binds all of the buttons to commands.
   */
  public void updateOI() {
    OperatorInterface prevOI = oi;
    oi = OISelector.getOperatorInterface();
    if (oi == prevOI) {
      return;
    }

    configureButtonBindings();
  }

  /** Use this method to define your button->command mappings. */
  private void configureButtonBindings() {

    configureDrivetrainCommands();
    configureVisionCommands();

    // register commands for other subsystems
    ArmCommandFactory.registerCommands(oi, arm);
    ElevatorCommandsFactory.registerCommands(oi, elevator);

    if (RobotConfig.getInstance().getDrivetrainType() == RobotConfig.DRIVETRAIN_TYPE.DIFFERENTIAL) {
      CrossSubsystemsCommandsFactory.registerCommands(oi, differentialDrivetrain, vision, arm);
    } else if (RobotConfig.getInstance().getDrivetrainType()
        == RobotConfig.DRIVETRAIN_TYPE.SWERVE) {
      CrossSubsystemsCommandsFactory.registerCommands(
          oi, swerveDrivetrain, vision, arm, elevator, manipulator, shooter);
    }

    // Endgame alerts
    new Trigger(
            () ->
                RobotBase.isTeleopEnabled()
                    && MatchState.getMatchTime() > 0.0
                    && MatchState.getMatchTime() <= Math.round(endgameAlert1.get()))
        .onTrue(
            Commands.run(() -> LEDs.getInstance().requestState(LEDs.States.ENDGAME_ALERT))
                .withTimeout(1));
    new Trigger(
            () ->
                RobotBase.isTeleopEnabled()
                    && MatchState.getMatchTime() > 0.0
                    && MatchState.getMatchTime() <= Math.round(endgameAlert2.get()))
        .onTrue(
            Commands.sequence(
                Commands.run(() -> LEDs.getInstance().requestState(LEDs.States.ENDGAME_ALERT))
                    .withTimeout(0.5),
                Commands.waitSeconds(0.25),
                Commands.run(() -> LEDs.getInstance().requestState(LEDs.States.ENDGAME_ALERT))
                    .withTimeout(0.5)));
  }

  private void configureDrivetrainCommands() {
    if (RobotConfig.getInstance().getDrivetrainType() == RobotConfig.DRIVETRAIN_TYPE.DIFFERENTIAL) {
      DifferentialDrivetrainCommandFactory.registerCommands(oi, differentialDrivetrain);
    } else if (RobotConfig.getInstance().getDrivetrainType()
        == RobotConfig.DRIVETRAIN_TYPE.SWERVE) {
      SwerveDrivetrainCommandFactory.registerCommands(oi, swerveDrivetrain, vision);
    }
  }

  private void configureVisionCommands() {
    // enable/disable vision
    oi.getVisionIsEnabledTrigger()
        .onTrue(
            Commands.runOnce(() -> vision.enable(true))
                .ignoringDisable(true)
                .withName("enable vision"));
    oi.getVisionIsEnabledTrigger()
        .onFalse(
            Commands.runOnce(() -> vision.enable(false))
                .ignoringDisable(true)
                .withName("disable vision"));
  }

  /**
   * Check if the alliance color has changed; if so, update the vision subsystem and Field2d
   * singleton.
   */
  public void checkAllianceColor() {
    Optional<Alliance> alliance = MatchState.getAlliance();
    if (alliance.isPresent() && alliance.get() != lastAlliance) {
      this.lastAlliance = alliance.get();
      Field2d.getInstance().updateAlliance(this.lastAlliance);
    }
  }

  public void setPathFollowingTargetPose(Pose2d pose) {
    AutonomousCommandsFactory.getInstance().setPathFollowingTargetPose(pose);
  }

  public void periodic() {
    // add robot-wide periodic code here
    visualization.update();

    // after everything that asks about the field's zones, log which zones the robot is in
    FieldZones.getInstance().update();
  }

  public void autonomousInit() {
    // add robot-wide code here that will be executed when autonomous starts
  }

  /** Resets the robot's pose to the Start Point, as the Start Point utility opmode does. */
  public void resetPoseToStartPoint() {
    if (RobotConfig.getInstance().getDrivetrainType() == RobotConfig.DRIVETRAIN_TYPE.DIFFERENTIAL) {
      differentialDrivetrain.resetPose(AutonomousCommandsFactory.START_POINT);
    } else if (RobotConfig.getInstance().getDrivetrainType()
        == RobotConfig.DRIVETRAIN_TYPE.SWERVE) {
      swerveDrivetrain.resetPose(AutonomousCommandsFactory.START_POINT);
    }
  }

  public void teleopInit() {
    // check if the alliance color has changed based on the FMS data; if the robot power cycled
    // during a match, this would be the first opportunity to check the alliance color based on FMS
    // data.
    this.checkAllianceColor();
  }
}
