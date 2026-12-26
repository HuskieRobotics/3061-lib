package first.robot.commands;

import bline.path.Path;
import com.pathplanner.lib.commands.PathPlannerAuto;
import first.lib.RobotConfig;
import first.lib.differential_drivetrain.DifferentialDrivetrain;
import first.lib.swerve_drivetrain.SwerveDrivetrain;
import first.lib.util.FieldConstants;
import first.lib.util.FieldFlipping;
import first.lib.util.OpModeCommands;
import first.lib.util.RobotOdometry;
import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

public class AutonomousCommandsFactory {

  public static String DO_NOTHING_AUTO_STR = "Do Nothing";

  /**
   * The pose to which the Start Point utility opmode resets the robot on the blue alliance, a known
   * location on the field: 3 m from the blue alliance wall and 3 m from the side wall to a blue
   * alliance driver's right, facing away from the blue alliance wall. The simulation starts there
   * too, as do the BLine tuning paths. On the red alliance, the Start Point is the matching spot on
   * the red alliance's side of the field (refer to getStartPoint). (The origin of the field is its
   * center, from 2027, and the positive x axis points toward the blue alliance wall.)
   */
  public static final Pose2d START_POINT =
      new Pose2d(
          FieldConstants.fieldLength / 2.0 - 3.0,
          FieldConstants.fieldWidth / 2.0 - 3.0,
          Rotation2d.PI);

  private static AutonomousCommandsFactory autonomousCommandFactory = null;

  // Drive Tuning Low and Drive Tuning High drive at these fractions of the maximum velocity for
  // these times, in each direction, and stop between driving forward and driving back. Each time
  // includes accelerating to the velocity (about 0.5 s at 80% of the maximum velocity), and is long
  // enough to see the velocity settle or oscillate: Drive Tuning Low needs about 1.5 m in each
  // direction, and Drive Tuning High about 8 m.
  private static final double DRIVE_TUNING_LOW_FRACTION = 0.1;
  private static final double DRIVE_TUNING_LOW_HOLD_SECS = 3.0;
  private static final double DRIVE_TUNING_HIGH_FRACTION = 0.8;
  private static final double DRIVE_TUNING_HIGH_HOLD_SECS = 2.0;
  private static final double DRIVE_TUNING_STOP_SECS = 1.0;

  /**
   * Returns the Start Point for the robot's alliance: START_POINT on the blue alliance, and
   * START_POINT flipped to the red alliance's side of the field on the red alliance, which is where
   * the BLine tuning paths start for the red alliance.
   *
   * @param flip true for the red alliance (refer to the drivetrain's shouldFlipAutoPath)
   * @return the Start Point, flipped if specified
   */
  public static Pose2d getStartPoint(boolean flip) {
    return flip ? FieldFlipping.flip(START_POINT) : START_POINT;
  }

  // groups under which the Driver Station lists the tuning and characterization utility opmodes
  private static final String PATH_TUNING = "Path Tuning";
  private static final String DRIVETRAIN_TUNING = "Drivetrain Tuning";

  private final Command doNothing = Commands.none().withName(DO_NOTHING_AUTO_STR);

  // Raised when a path or auto file can't be loaded (refer to loadPath and loadPathPlannerAuto),
  // listing every such file; the robot code still starts, and the opmode does nothing.
  private final Alert pathFileMissingAlert =
      new Alert("autoPathFileMissing", "Could not load the specified path file.", Alert.Level.HIGH);
  private final List<String> missingPathFiles = new ArrayList<>();

  // Used by game-specific autos (none are in 3061-lib), which restart matchTimer when they start;
  // until then, it reads 0 and fallenBehindPath never reports the robot as fallen behind.
  private Timer matchTimer;
  private Pose2d currentTargetPose;
  private final Debouncer fallenBehindPathDebouncer = new Debouncer(0.2);

  /**
   * Returns the singleton instance of this class.
   *
   * @return the singleton instance of this class
   */
  public static AutonomousCommandsFactory getInstance() {
    if (autonomousCommandFactory == null) {
      autonomousCommandFactory = new AutonomousCommandsFactory();
    }
    return autonomousCommandFactory;
  }

  private AutonomousCommandsFactory() {
    matchTimer = new Timer();
    currentTargetPose = new Pose2d();
  }

  /**
   * Returns the command for the auto selected on the Driver Station. The Driver Station reports the
   * selected auto only while it is set to autonomous (as it is before a match).
   *
   * @return the selected auto's command, or the Do Nothing command if no auto is selected
   */
  public Command getAutonomousCommand() {
    Command selected = OpModeCommands.getSelected(RobotMode.AUTONOMOUS);
    return selected != null ? selected : doNothing;
  }

  public void configureAutoCommands(SwerveDrivetrain drivetrain) {
    // add each auto as an autonomous opmode on the Driver Station
    OpModeCommands.add(RobotMode.AUTONOMOUS, DO_NOTHING_AUTO_STR, doNothing);

    // The setup, tuning, and characterization routines below are utility opmodes rather than autos,
    // so that only autos are listed for autonomous. Select one on the Driver Station and enable in
    // utility mode to run it; disable to stop it.

    /************ Start Point ************
     *
     * useful for initializing the pose of the robot to a known location
     *
     */

    Command startPoint =
        Commands.runOnce(
                () -> drivetrain.resetPose(getStartPoint(drivetrain.shouldFlipAutoPath())),
                drivetrain)
            .withName("Start Point");
    OpModeCommands.add(RobotMode.UTILITY, "Start Point", startPoint);

    /************ Auto Tuning ************
     *
     * useful for tuning the autonomous PID controllers for BLine
     *
     */
    OpModeCommands.add(
        RobotMode.UTILITY,
        PATH_TUNING,
        "Translation Tuning",
        createTuningAutoPath("translationTuning", drivetrain, true));
    OpModeCommands.add(
        RobotMode.UTILITY,
        PATH_TUNING,
        "Rotation Tuning",
        createTuningAutoPath("rotationTuning", drivetrain, true));
    OpModeCommands.add(
        RobotMode.UTILITY,
        PATH_TUNING,
        "Cross Track Reset Pose",
        createTuningAutoPath("cte-start", drivetrain, true));
    OpModeCommands.add(
        RobotMode.UTILITY,
        PATH_TUNING,
        "Cross Track Tuning",
        createTuningAutoPath("crossTrackTuning", drivetrain, false));
    OpModeCommands.add(
        RobotMode.UTILITY,
        PATH_TUNING,
        "first-straight",
        createTuningAutoPath("first-straight", drivetrain, true));

    /************ Drive Tuning Low and Drive Tuning High ************
     *
     * useful for tuning the drive motors' velocity gains, following CTRE's procedure for
     * TorqueCurrentFOC: with kP low, adjust kS until the robot reaches the low velocity, and kV
     * until it reaches the high velocity, repeating until neither changes; then increase kP at the
     * high velocity until the velocity oscillates, and back it off. Each drives forward, holds its
     * velocity, stops, and drives back.
     *
     */
    OpModeCommands.add(
        RobotMode.UTILITY,
        DRIVETRAIN_TUNING,
        "Drive Tuning Low",
        getDriveTuningLowCommand(drivetrain));
    OpModeCommands.add(
        RobotMode.UTILITY,
        DRIVETRAIN_TUNING,
        "Drive Tuning High",
        getDriveTuningHighCommand(drivetrain));

    /************ Swerve Rotation Tuning ************
     *
     * useful for tuning the swerve module rotation PID controller
     *
     */
    OpModeCommands.add(
        RobotMode.UTILITY,
        DRIVETRAIN_TUNING,
        "Swerve Rotation Tuning",
        this.getSwerveRotationTuningCommand(drivetrain));

    /************ Drive Wheel Radius Characterization ************
     *
     * useful for characterizing the drive wheel Radius
     *
     */
    OpModeCommands.add( // start by driving slowing in a circle to align wheels
        RobotMode.UTILITY,
        DRIVETRAIN_TUNING,
        "Drive Wheel Radius Characterization",
        this.getDriveWheelRadiusCharacterizationCommand(drivetrain));

    /************ Drive Wheel Radius Check ************
     *
     * useful for checking/characterizing the drive wheel radius
     *
     */
    OpModeCommands.add( // start by driving slowing in a circle to align wheels
        RobotMode.UTILITY,
        DRIVETRAIN_TUNING,
        "Drive Wheel Radius Check",
        this.getDriveWheelRadiusCheckCommand(drivetrain));
  }

  public void configureAutoCommands(DifferentialDrivetrain drivetrain) {
    // add each auto as an autonomous opmode on the Driver Station
    OpModeCommands.add(RobotMode.AUTONOMOUS, DO_NOTHING_AUTO_STR, doNothing);

    /************ Start Point ************
     *
     * useful for initializing the pose of the robot to a known location
     *
     */

    Command startPoint =
        Commands.runOnce(
            () -> drivetrain.resetPose(getStartPoint(drivetrain.shouldFlipAutoPath())), drivetrain);
    // a utility opmode rather than an auto, so that only autos are listed for autonomous
    OpModeCommands.add(RobotMode.UTILITY, "Start Point", startPoint);

    /************ Differential Auto ************
     *
     * example PathPlanner auto for XRP
     *
     */

    OpModeCommands.add(
        RobotMode.AUTONOMOUS, "Differential Example", loadPathPlannerAuto("Differential Auto"));
  }

  private Command getDriveTuningLowCommand(SwerveDrivetrain drivetrain) {
    double velocity =
        DRIVE_TUNING_LOW_FRACTION * RobotConfig.getInstance().getRobotMaxVelocityMPS();
    return Commands.sequence(
            Commands.runOnce(drivetrain::disableFieldRelative, drivetrain),
            Commands.run(() -> drivetrain.drive(velocity, 0.0, 0.0, false, false), drivetrain)
                .withTimeout(DRIVE_TUNING_LOW_HOLD_SECS),
            Commands.run(() -> drivetrain.drive(0.0, 0.0, 0.0, false, false), drivetrain)
                .withTimeout(DRIVE_TUNING_STOP_SECS),
            Commands.run(() -> drivetrain.drive(-velocity, 0.0, 0.0, false, false), drivetrain)
                .withTimeout(DRIVE_TUNING_LOW_HOLD_SECS),
            Commands.runOnce(() -> drivetrain.drive(0.0, 0.0, 0.0, false, false), drivetrain))
        .withName("Drive Tuning Low");
  }

  private Command getDriveTuningHighCommand(SwerveDrivetrain drivetrain) {
    double velocity =
        DRIVE_TUNING_HIGH_FRACTION * RobotConfig.getInstance().getRobotMaxVelocityMPS();
    return Commands.sequence(
            Commands.runOnce(drivetrain::disableFieldRelative, drivetrain),
            Commands.run(() -> drivetrain.drive(velocity, 0.0, 0.0, false, false), drivetrain)
                .withTimeout(DRIVE_TUNING_HIGH_HOLD_SECS),
            Commands.run(() -> drivetrain.drive(0.0, 0.0, 0.0, false, false), drivetrain)
                .withTimeout(DRIVE_TUNING_STOP_SECS),
            Commands.run(() -> drivetrain.drive(-velocity, 0.0, 0.0, false, false), drivetrain)
                .withTimeout(DRIVE_TUNING_HIGH_HOLD_SECS),
            Commands.runOnce(() -> drivetrain.drive(0.0, 0.0, 0.0, false, false), drivetrain))
        .withName("Drive Tuning High");
  }

  private Command getSwerveRotationTuningCommand(SwerveDrivetrain drivetrain) {
    return Commands.sequence(
            Commands.runOnce(drivetrain::enableFieldRelative, drivetrain),
            Commands.repeatingSequence(
                Commands.deadline(
                    Commands.waitSeconds(2.0),
                    Commands.run(() -> drivetrain.drive(0.1, 0.1, 0.0, true, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(2.0),
                    Commands.run(() -> drivetrain.drive(-0.1, 0.1, 0.0, true, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(2.0),
                    Commands.run(() -> drivetrain.drive(-0.1, -0.1, 0.0, true, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(2.0),
                    Commands.run(() -> drivetrain.drive(0.1, -0.1, 0.0, true, false), drivetrain))))
        .withName("Swerve Rotation Tuning");
  }

  private Command getDriveWheelRadiusCharacterizationCommand(SwerveDrivetrain drivetrain) {
    return CharacterizationCommands.wheelRadiusCharacterization(drivetrain);
  }

  private Command getDriveWheelRadiusCheckCommand(SwerveDrivetrain drivetrain) {
    return Commands.sequence(
        Commands.deadline(
            Commands.waitSeconds(1.0),
            Commands.run(() -> drivetrain.drive(0.5, 0.0, 0.0, true, false), drivetrain)),
        Commands.run(() -> drivetrain.drive(0.0, 0.0, 0.0, true, false), drivetrain));
  }

  /**
   * Loads the specified BLine path. A path that can't be loaded (e.g., its file is missing or isn't
   * valid) is reported by pathFileMissingAlert and on the Driver Station console instead of
   * throwing: these paths are loaded while the robot code starts, so throwing would keep the robot
   * code from starting at all.
   *
   * @param pathName the name of the path's file in the deploy directory's autos/paths folder,
   *     without ".json"
   * @return the path, or an empty optional if it can't be loaded
   */
  private Optional<Path> loadPath(String pathName) {
    try {
      return Optional.of(new Path(pathName));
    } catch (RuntimeException e) {
      // BLine's message starts with the file's name
      reportMissingPathFile(pathName + ".json", e.getMessage());
      return Optional.empty();
    }
  }

  /**
   * Loads the specified PathPlanner auto. PathPlanner doesn't throw if the auto's file is missing:
   * it reports the error on the Driver Station console and does nothing. The file is checked first
   * so that a missing auto is also reported by pathFileMissingAlert.
   *
   * @param autoName the name of the auto's file in the deploy directory's pathplanner/autos folder,
   *     without ".auto"
   * @return the auto, or a command that does nothing if its file is missing
   */
  private Command loadPathPlannerAuto(String autoName) {
    File autoFile =
        new File(Filesystem.getDeployDirectory(), "pathplanner/autos/" + autoName + ".auto");
    if (!autoFile.exists()) {
      reportMissingPathFile(autoName + ".auto", autoFile + " not found");
      return Commands.none().withName(autoName);
    }
    return new PathPlannerAuto(autoName);
  }

  private void reportMissingPathFile(String fileName, String error) {
    missingPathFiles.add(fileName);
    pathFileMissingAlert.setText(
        "Could not load the path file(s), so their opmodes do nothing: "
            + String.join(", ", missingPathFiles));
    pathFileMissingAlert.set(true);
    DriverStationErrors.reportError("Could not load the path file " + error, false);
  }

  private Command createTuningAutoPath(
      String autoName, SwerveDrivetrain drivetrain, boolean resetPose) {
    Optional<Path> loadedPath = loadPath(autoName);
    if (loadedPath.isEmpty()) {
      return Commands.none().withName(autoName);
    }
    Path path = loadedPath.get();
    // the pose reset and the wheels' direction use the path as BLine follows it, which is flipped
    // on the red alliance
    Command resetPathCommand =
        resetPose
            ? Commands.runOnce(() ->
                drivetrain.resetPose(
                    asFollowed(path, drivetrain.shouldFlipAutoPath()).getStartPose()))
            : Commands.none();
    return Commands.sequence(
            Commands.runOnce(drivetrain::captureInitialConditions),
            resetPathCommand,
            Commands.runOnce(() ->
                drivetrain.pointWheelsAt(
                    asFollowed(path, drivetrain.shouldFlipAutoPath())
                        .getInitialModuleDirection(drivetrain::getPose))),
            drivetrain.getPathBuilder().build(path))
        .withName(autoName);
  }

  /**
   * Returns the specified path as BLine follows it. A path is authored for the blue alliance, and
   * each time a path's command starts, BLine follows a copy of it, flipped if the drivetrain's
   * shouldFlipAutoPath is true (refer to SwerveDrivetrain's path builder).
   *
   * @param path the path, as authored
   * @param flip true to flip it to the red alliance
   * @return a copy of the path, flipped if specified; the path itself isn't changed
   */
  static Path asFollowed(Path path, boolean flip) {
    return path.copy().setFlipped(flip);
  }

  // fallenBehindPath, setStartingPoseForAuto and getCustomMatchTime are for game-specific autos,
  // which 3061-lib doesn't have.
  private boolean fallenBehindPath() {
    Pose2d pose = RobotOdometry.getInstance().getEstimatedPose();

    Transform2d diff = pose.minus(getPathFollowingTargetPose());
    double dist = Math.hypot(diff.getX(), diff.getY());

    // check match timer to make sure we don't trigger this if the target pose isn't updated yet
    boolean fallenBehind =
        fallenBehindPathDebouncer.calculate(matchTimer.get() > 0.5 && dist > 2.0);

    Logger.recordOutput("Auto/FallenBehindPath/Difference", dist);
    Logger.recordOutput("Auto/FallenBehindPath/FallenBehind", fallenBehind);

    return fallenBehind;
  }

  private Command setStartingPoseForAuto(Pose2d startingPose, SwerveDrivetrain drivetrain) {
    return Commands.runOnce(() -> {
      Pose2d pose = startingPose;
      if (drivetrain.shouldFlipAutoPath()) {
        pose = FieldFlipping.flip(startingPose);
      }
      drivetrain.resetPose(pose);
    });
  }

  public void setPathFollowingTargetPose(Pose2d pose) {
    currentTargetPose = pose;
  }

  public Pose2d getPathFollowingTargetPose() {
    return currentTargetPose;
  }

  public double getCustomMatchTime() {
    return matchTimer.get();
  }
}
