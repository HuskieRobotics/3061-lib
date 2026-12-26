package first.robot.commands;

import first.lib.RobotConfig;
import first.lib.differential_drivetrain.DifferentialDrivetrain;
import first.lib.leds.LEDs;
import first.lib.subsystem.FaultReporter;
import first.lib.swerve_drivetrain.SwerveDrivetrain;
import first.lib.util.FieldConstants;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.RobotOdometry;
import first.lib.util.SysIdRoutineChooser;
import first.lib.vision.Vision;
import first.robot.operator_interface.OperatorInterface;
import first.robot.subsystems.arm.Arm;
import first.robot.subsystems.arm.ArmConstants;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.manipulator.Manipulator;
import first.robot.subsystems.shooter.Shooter;
import java.util.List;
import java.util.Optional;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.trajectory.TrapezoidProfile;

public class CrossSubsystemsCommandsFactory {

  private static final LoggedTunableNumber driveXKp =
      new LoggedTunableNumber(
          "DriveToPoseExample/DriveXKp", RobotConfig.getInstance().getDriveToPoseDriveXKP());
  private static final LoggedTunableNumber driveYKp =
      new LoggedTunableNumber(
          "DriveToPoseExample/DriveYKp", RobotConfig.getInstance().getDriveToPoseDriveYKP());
  private static final LoggedTunableNumber driveXKd =
      new LoggedTunableNumber(
          "DriveToPoseExample/DriveXKd", RobotConfig.getInstance().getDriveToPoseDriveXKD());
  private static final LoggedTunableNumber driveYKd =
      new LoggedTunableNumber(
          "DriveToPoseExample/DriveYKd", RobotConfig.getInstance().getDriveToPoseDriveYKD());
  private static final LoggedTunableNumber driveKi =
      new LoggedTunableNumber("DriveToPoseExample/DriveKi", 0);
  private static final LoggedTunableNumber thetaKp =
      new LoggedTunableNumber(
          "DriveToPoseExample/ThetaKp", RobotConfig.getInstance().getDriveToPoseThetaKP());
  private static final LoggedTunableNumber thetaKd =
      new LoggedTunableNumber(
          "DriveToPoseExample/ThetaKd", RobotConfig.getInstance().getDriveToPoseThetaKD());
  private static final LoggedTunableNumber thetaKi =
      new LoggedTunableNumber(
          "DriveToPoseExample/ThetaKi", RobotConfig.getInstance().getDriveToPoseThetaKI());

  private static final LoggedTunableNumber driveToPoseMaxVelocity =
      new LoggedTunableNumber(
          "DriveToBank/DriveToPoseMaxVelocity",
          RobotConfig.getInstance().getDriveToPoseDriveMaxVelocityMPS());
  private static final LoggedTunableNumber driveToPoseMaxAcceleration =
      new LoggedTunableNumber(
          "DriveToBank/DriveToPoseMaxAcceleration",
          RobotConfig.getInstance().getDriveToPoseDriveMaxAccelerationMPSPS());

  public static final ProfiledPIDController xController =
      new ProfiledPIDController(
          driveXKp.get(),
          driveKi.get(),
          driveXKd.get(),
          new TrapezoidProfile.Constraints(
              driveToPoseMaxVelocity.get(), driveToPoseMaxAcceleration.get()));
  public static final ProfiledPIDController yController =
      new ProfiledPIDController(
          driveYKp.get(),
          driveKi.get(),
          driveYKd.get(),
          new TrapezoidProfile.Constraints(
              driveToPoseMaxVelocity.get(), driveToPoseMaxAcceleration.get()));
  public static final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          thetaKp.get(),
          thetaKi.get(),
          thetaKd.get(),
          new TrapezoidProfile.Constraints(
              RobotConfig.getInstance().getDriveToPoseTurnMaxVelocityRPS(),
              RobotConfig.getInstance().getDriveToPoseTurnMaxAccelerationRPSPS()));

  private CrossSubsystemsCommandsFactory() {}

  public static void registerCommands(
      OperatorInterface oi,
      SwerveDrivetrain swerveDrivetrain,
      Vision vision,
      Arm arm,
      Elevator elevator,
      Manipulator manipulator,
      Shooter shooter) {

    oi.getClearAllFaults()
        .onTrue(FaultReporter.getInstance().getClearAllFaultsCommand().ignoringDisable(true));
    oi.getCheckForFaults()
        .onTrue(FaultReporter.getInstance().getCheckForFaultsCommand().ignoringDisable(true));

    oi.getDriveToPoseButton().onTrue(getDriveToPoseCommand(swerveDrivetrain, elevator, oi));
    oi.getOverrideDriveToPoseButton().onTrue(getDriveToPoseOverrideCommand(swerveDrivetrain, oi));

    oi.getSimulateCollisionButton()
        .onTrue(
            Commands.runOnce(() ->
                swerveDrivetrain.resetPose(
                    RobotOdometry.getInstance()
                        .getEstimatedPose()
                        .plus(new Transform2d(3.0, 3.0, new Rotation2d())))));

    configureCrossSubsystemsTriggers(arm, elevator, manipulator, shooter, swerveDrivetrain);

    oi.getInterruptAll()
        .onTrue(
            getInterruptAllCommand(
                arm, elevator, manipulator, shooter, swerveDrivetrain, vision, oi));

    oi.getSnakeDriveButton().toggleOnTrue(getSnakeDriveCommand(oi, swerveDrivetrain));

    registerSysIdCommands(oi);
  }

  public static void registerCommands(
      OperatorInterface oi, DifferentialDrivetrain differentialDrivetrain, Vision vision, Arm arm) {

    oi.getInterruptAll().onTrue(getInterruptAllCommand(arm, differentialDrivetrain, vision, oi));

    registerSysIdCommands(oi);
  }

  public static Command getSnakeDriveCommand(OperatorInterface oi, SwerveDrivetrain drivetrain) {
    TeleopSwerve snakeDrive =
        new TeleopSwerve(
            drivetrain,
            oi::getTranslateX,
            oi::getTranslateY,
            oi::getRotate,
            () -> {
              if (Math.hypot(oi.getTranslateX(), oi.getTranslateY()) > 0.06) {
                // face the direction in which the robot is driving: the stick is relative to the
                // driver, as are the velocities that the drivetrain turns to be relative to the
                // field; so, turn the stick's direction the same way
                Rotation2d stickDirection = new Rotation2d(oi.getTranslateX(), oi.getTranslateY());
                return Optional.of(
                    drivetrain.isDriverForwardNegativeX()
                        ? stickDirection.plus(Rotation2d.PI)
                        : stickDirection);
              } else {
                return Optional.empty();
              }
            });
    snakeDrive.setName("Snake Drive Command");
    return snakeDrive;
  }

  private static void configureCrossSubsystemsTriggers(
      Arm arm,
      Elevator elevator,
      Manipulator manipulator,
      Shooter shooter,
      SwerveDrivetrain swerveDrivetrain) {
    /* add triggers for cross-subsystem interactions */
  }

  private static void registerSysIdCommands(OperatorInterface oi) {
    // The SysId routine is selected as a utility opmode on the Driver Station; so, the SysId
    // buttons only work in utility mode, which is never used in a match. The routines are only
    // listed in tuning mode (refer to SysIdRoutineChooser).
    oi.getSysIdDynamicForward()
        .and(RobotState::isUtility)
        .whileTrue(SysIdRoutineChooser.getInstance().getDynamicForward());
    oi.getSysIdDynamicReverse()
        .and(RobotState::isUtility)
        .whileTrue(SysIdRoutineChooser.getInstance().getDynamicReverse());
    oi.getSysIdQuasistaticForward()
        .and(RobotState::isUtility)
        .whileTrue(SysIdRoutineChooser.getInstance().getQuasistaticForward());
    oi.getSysIdQuasistaticReverse()
        .and(RobotState::isUtility)
        .whileTrue(SysIdRoutineChooser.getInstance().getQuasistaticReverse());
  }

  private static Command getInterruptAllCommand(
      Arm arm,
      Elevator elevator,
      Manipulator manipulator,
      Shooter shooter,
      SwerveDrivetrain swerveDrivetrain,
      Vision vision,
      OperatorInterface oi) {
    return Commands.parallel(
            SwerveDrivetrainCommandFactory.getDefaultTeleopSwerveCommand(oi, swerveDrivetrain),
            Commands.runOnce(() -> vision.specifyCamerasToConsider(List.of(0, 1, 2, 3))),
            Commands.runOnce(
                () -> arm.setAngleRotations(ArmConstants.LOWER_ANGLE_LIMIT_ROTATIONS), arm),
            Commands.runOnce(
                () -> elevator.goToPosition(ElevatorConstants.Positions.BOTTOM), elevator),
            Commands.runOnce(manipulator::resetStateMachine, manipulator),
            Commands.runOnce(shooter::setIdleVelocity, shooter))
        .withName("interrupt all");
  }

  private static Command getInterruptAllCommand(
      Arm arm, DifferentialDrivetrain differentialDrivetrain, Vision vision, OperatorInterface oi) {
    return Commands.parallel(
            new ArcadeDrive(differentialDrivetrain, oi::getTranslateX, oi::getRotate),
            Commands.runOnce(() -> vision.specifyCamerasToConsider(List.of(0, 1, 2, 3))),
            Commands.runOnce(
                () -> arm.setAngleRotations(ArmConstants.LOWER_ANGLE_LIMIT_ROTATIONS), arm))
        .withName("interrupt all");
  }

  private static Command getDriveToPoseCommand(
      SwerveDrivetrain swerveDrivetrain, Elevator elevator, OperatorInterface oi) {
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
    DriveToPose driveToPose =
        new DriveToPose(
            swerveDrivetrain,
            CrossSubsystemsCommandsFactory::getTargetPose,
            xController,
            yController,
            thetaController,
            new Transform2d(0.10, 0.05, Rotation2d.fromDegrees(5.0)),
            true,
            atPose ->
                LEDs.getInstance()
                    .requestState(atPose ? LEDs.States.AT_POSE : LEDs.States.AUTO_DRIVING_TO_POSE),
            CrossSubsystemsCommandsFactory::updatePIDConstants,
            5.0);
    driveToPose.setName("drive to pose");
    return driveToPose;
  }

  private static Command getDriveToPoseOverrideCommand(
      SwerveDrivetrain drivetrain, OperatorInterface oi) {
    return SwerveDrivetrainCommandFactory.getDefaultTeleopSwerveCommand(oi, drivetrain)
        .withName("Override driveToPose");
  }

  private static Pose2d getTargetPose() {
    // an example target: 2 m from the blue alliance wall and 0.97 m to a blue alliance driver's
    // left
    // of the field's center line, facing to the driver's left (the origin of the field is its
    // center, from 2027, and the positive x axis points toward the blue alliance wall)
    return new Pose2d(
        FieldConstants.fieldLength / 2.0 - 2.0,
        FieldConstants.fieldWidth / 2.0 - 5.0,
        Rotation2d.fromDegrees(-90.0));
  }

  private static void updatePIDConstants(Transform2d poseDifference) {
    // Update from tunable numbers
    // each axis has its own gains (driveKi is shared), so each controller is updated only from its
    // own axis's gains
    LoggedTunableNumber.ifChanged(
        xController.hashCode(),
        pid -> xController.setPID(pid[0], pid[1], pid[2]),
        driveXKp,
        driveKi,
        driveXKd);

    LoggedTunableNumber.ifChanged(
        yController.hashCode(),
        pid -> yController.setPID(pid[0], pid[1], pid[2]),
        driveYKp,
        driveKi,
        driveYKd);

    LoggedTunableNumber.ifChanged(
        thetaController.hashCode(),
        pid -> thetaController.setPID(pid[0], pid[1], pid[2]),
        thetaKp,
        thetaKi,
        thetaKd);
  }
}
