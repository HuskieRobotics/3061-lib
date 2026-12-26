package first.robot.commands;

import bline.path.Path;
import com.pathplanner.lib.commands.PathPlannerAuto;
import first.lib.differential_drivetrain.DifferentialDrivetrain;
import first.lib.swerve_drivetrain.SwerveDrivetrain;
import first.lib.util.FieldConstants;
import first.lib.util.FieldFlipping;
import first.lib.util.OpModeCommands;
import first.lib.util.RobotOdometry;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

public class AutonomousCommandsFactory {

  public static String DO_NOTHING_AUTO_STR = "Do Nothing";

  /**
   * The pose to which the Start Point utility opmode resets the robot, a known location on the
   * field: 3 m from the blue alliance wall and 3 m from the side wall to a blue alliance driver's
   * right, facing away from the blue alliance wall. The simulation starts there too, as do the
   * BLine tuning paths. (The origin of the field is its center, from 2027, and the positive x axis
   * points toward the blue alliance wall.)
   */
  public static final Pose2d START_POINT =
      new Pose2d(
          FieldConstants.fieldLength / 2.0 - 3.0,
          FieldConstants.fieldWidth / 2.0 - 3.0,
          Rotation2d.PI);

  private static AutonomousCommandsFactory autonomousCommandFactory = null;

  // groups under which the Driver Station lists the tuning and characterization utility opmodes
  private static final String PATH_TUNING = "Path Tuning";
  private static final String DRIVETRAIN_TUNING = "Drivetrain Tuning";

  private final Command doNothing = Commands.none().withName(DO_NOTHING_AUTO_STR);

  private final Alert pathFileMissingAlert =
      new Alert("autoPathFileMissing", "Could not find the specified path file.", Alert.Level.HIGH);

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
        Commands.runOnce(() -> drivetrain.resetPose(START_POINT), drivetrain)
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

    /************ Drive Velocity Tuning ************
     *
     * useful for tuning the drive velocity PID controller
     *
     */
    OpModeCommands.add(
        RobotMode.UTILITY,
        DRIVETRAIN_TUNING,
        "Drive Velocity Tuning",
        this.getDriveVelocityTuningCommand(drivetrain));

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

    Command startPoint = Commands.runOnce(() -> drivetrain.resetPose(START_POINT), drivetrain);
    // a utility opmode rather than an auto, so that only autos are listed for autonomous
    OpModeCommands.add(RobotMode.UTILITY, "Start Point", startPoint);

    /************ Differential Auto ************
     *
     * example PathPlanner auto for XRP
     *
     */

    OpModeCommands.add(
        RobotMode.AUTONOMOUS, "Differential Example", new PathPlannerAuto("Differential Auto"));
  }

  private Command getDriveVelocityTuningCommand(SwerveDrivetrain drivetrain) {
    return Commands.sequence(
            Commands.runOnce(drivetrain::disableFieldRelative, drivetrain),
            Commands.repeatingSequence(
                Commands.deadline(
                    Commands.waitSeconds(1.0),
                    Commands.run(() -> drivetrain.drive(2.0, 0.0, 0.0, false, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(1.0),
                    Commands.run(() -> drivetrain.drive(-0.5, 0.0, 0.0, false, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(1.0),
                    Commands.run(() -> drivetrain.drive(1.0, 0.0, 0.0, false, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(1.0),
                    Commands.run(() -> drivetrain.drive(3.0, 0.0, 0.0, false, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(2.0),
                    Commands.run(() -> drivetrain.drive(1.0, 0.0, 0.0, false, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(2.0),
                    Commands.run(() -> drivetrain.drive(-1.0, 0.0, 0.0, false, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(1.0),
                    Commands.run(() -> drivetrain.drive(-3.0, 0.0, 0.0, false, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(2.0),
                    Commands.run(
                        () -> drivetrain.drive(-1.0, 0.0, 0.0, false, false), drivetrain))))
        .withName("Drive Velocity Tuning");
  }

  private Command getSwerveRotationTuningCommand(SwerveDrivetrain drivetrain) {
    return Commands.sequence(
            Commands.runOnce(drivetrain::enableFieldRelative, drivetrain),
            Commands.repeatingSequence(
                Commands.deadline(
                    Commands.waitSeconds(0.5),
                    Commands.run(() -> drivetrain.drive(0.1, 0.1, 0.0, true, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(0.5),
                    Commands.run(() -> drivetrain.drive(-0.1, 0.1, 0.0, true, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(0.5),
                    Commands.run(() -> drivetrain.drive(-0.1, -0.1, 0.0, true, false), drivetrain)),
                Commands.deadline(
                    Commands.waitSeconds(0.5),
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

  private Command createTuningAutoPath(
      String autoName, SwerveDrivetrain drivetrain, boolean resetPose) {
    Path path = new Path(autoName);
    Command resetPathCommand =
        resetPose
            ? Commands.runOnce(() -> drivetrain.resetPose(path.getStartPose()))
            : Commands.none();
    return Commands.sequence(
            Commands.runOnce(drivetrain::captureInitialConditions),
            resetPathCommand,
            Commands.runOnce(() ->
                drivetrain.pointWheelsAt(path.getInitialModuleDirection(drivetrain::getPose))),
            drivetrain.getPathBuilder().build(path))
        .withName(autoName);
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
