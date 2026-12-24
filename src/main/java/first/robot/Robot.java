/*
 * Initially from https://github.com/Mechanical-Advantage/RobotCode2022
 */

package first.robot;

import bline.commands.FollowPathV2;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;
import com.pathplanner.lib.util.PathPlannerLogging;
import first.lib.Phoenix6Util;
import first.lib.RobotConfig;
import first.lib.leds.LEDs;
import first.lib.util.LoggedTracer;
import first.lib.util.LoopBenchmark;
import first.lib.util.OpModeCommands;
import first.lib.util.SystemTimeValidReader;
import first.robot.Constants.Mode;
import first.robot.commands.AutonomousCommandsFactory;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.net.WebServer;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Filesystem;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

@java.lang.SuppressWarnings({"java:S1192", "java:S106"})

/**
 * This class models the entire Robot. It extends from LoggedRobot instead of TimedRobot as required
 * to leverage AdvantageKit's logging features.
 */
public class Robot extends LoggedRobot {
  private static final double LOW_BATTERY_VOLTAGE = 10.0;
  private static final double LOW_BATTERY_DISABLED_TIME = 1.5;
  private static final double CAN_ERROR_TIME_THRESHOLD = 0.5; // Seconds to disable alert
  private static final double CANIVORE_ERROR_TIME_THRESHOLD = 0.5;

  // A loop overrun is warned of on the console only when the loop takes this long (ten loops),
  // rather than AdvantageKit's default of four; LoggedTracer and AdvantageKit's
  // LoggedRobot/FullCycleMS log every loop's time (refer to docs/performance.md), and printing
  // where the time went adds work when the loop is already slow
  private static final double LOOP_OVERRUN_WARNING_SECS = 0.2;

  // On the robot, CTRE's signal logger writes its hoot files to this folder, and AdvantageKit
  // copies them into its log as they are written, so that each log has everything; refer to
  // https://docs.advantagekit.org/features/built-in-logging/vendor-log-capture
  private static final String VENDOR_LOG_DIRECTORY = "/home/systemcore/logs/";

  private RobotContainer robotContainer;
  private Command autonomousCommand;
  private double autoStart;
  private boolean autoMessagePrinted;
  private CANBus canivoreBus;
  private long teleopOpModeId;

  private final Timer disabledTimer = new Timer();
  private final Timer canInitialErrorTimer = new Timer();
  private final Timer canivoreErrorTimer = new Timer();

  private final Alert signalLogErrorAlert =
      new Alert(
          "signalLogError",
          "SignalLogger error detected: setting its path or starting it failed.",
          Alert.Level.HIGH);

  private final Alert canivoreErrorAlert =
      new Alert(
          "CANivoreError",
          "CANivore error detected, robot may not be controllable.",
          Alert.Level.HIGH);
  private final Alert logReceiverQueueAlert =
      new Alert(
          "logReceiverQueueError",
          "Logging queue exceeded capacity, data will NOT be logged.",
          Alert.Level.HIGH);
  private final Alert lowBatteryAlert =
      new Alert(
          "lowBattery",
          "Battery voltage is very low, consider turning off the robot or replacing the battery.",
          Alert.Level.MEDIUM);
  private final Alert jitAlert =
      new Alert("jit", "Please wait to enable, JITing in progress.", Alert.Level.MEDIUM);

  private final Alert noAutoSelectedAlert =
      new Alert("noAutoSelected", "No auto selected: please select an auto", Alert.Level.MEDIUM);

  /** Create a new Robot. */
  public Robot() {
    // first, since setting the timeout also starts timing: LoggedRobot started it at its default,
    // which constructing the robot would exceed
    setLoopOverrunWarningTimeout(LOOP_OVERRUN_WARNING_SECS);
    CommandScheduler.getInstance().setPeriod(LOOP_OVERRUN_WARNING_SECS);

    // start code loading LED animation
    LEDs.getInstance();

    // Record metadata
    Logger.recordMetadata("Robot", Constants.getRobot().toString());
    Logger.recordMetadata("TuningMode", Boolean.toString(Constants.TUNING_MODE));
    Logger.recordMetadata("RuntimeType", getRuntimeType().toString());
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    switch (BuildConstants.DIRTY) {
      case 0:
        Logger.recordMetadata("GitDirty", "All changes committed");
        break;
      case 1:
        Logger.recordMetadata("GitDirty", "Uncomitted changes");
        break;
      default:
        Logger.recordMetadata("GitDirty", "Unknown");
        break;
    }

    // Set up data receivers & replay source
    switch (Constants.getMode()) {
      case REAL:
        // Running on a real robot, log to a USB stick ("/U/logs"), with XZ compression
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        Logger.setVendorLogDirectory(VENDOR_LOG_DIRECTORY);
        break;

      case SIM:
        // Running a physics simulator, log to NT
        Logger.addDataReceiver(new NT4Publisher());
        Logger.addDataReceiver(new WPILOGWriter());
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        // write the replayed log without compression, whether or not the original was compressed
        Logger.addDataReceiver(
            new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")).withNoCompression());
        break;
    }

    // Start AdvantageKit logger
    Logger.start();

    // start Elastic Dashboard server
    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());

    // DO THIS FIRST
    // Pathfinding.setPathfinder(new LocalADStarAK());

    // Start system time valid reader
    SystemTimeValidReader.start();

    // Log active commands
    Map<String, Integer> commandCounts = new HashMap<>();
    BiConsumer<Command, Boolean> logCommandFunction =
        (Command command, Boolean active) -> {
          String name = command.getName();
          int count = commandCounts.getOrDefault(name, 0) + (Boolean.TRUE.equals(active) ? 1 : -1);
          commandCounts.put(name, count);
          Logger.recordOutput(
              "CommandsUnique/" + name + "_" + Integer.toHexString(command.hashCode()), active);
          Logger.recordOutput("CommandsAll/" + name, count > 0);
        };
    CommandScheduler.getInstance()
        .onCommandInitialize((Command command) -> logCommandFunction.accept(command, true));
    CommandScheduler.getInstance()
        .onCommandFinish((Command command) -> logCommandFunction.accept(command, false));
    CommandScheduler.getInstance()
        .onCommandInterrupt((Command command) -> logCommandFunction.accept(command, false));

    // Default to blue alliance in sim
    if (Constants.getMode() == Constants.Mode.SIM) {
      DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
      DriverStationSim.notifyNewData();
    }

    // Logging of PathPlanner autonomous paths
    // Logging callback for current robot pose
    PathPlannerLogging.setLogCurrentPoseCallback(
        pose -> Logger.recordOutput("PathFollowing/currentPose", pose));

    // Logging callback for target robot pose
    PathPlannerLogging.setLogTargetPoseCallback(pose -> {
      Logger.recordOutput("PathFollowing/targetPose", pose);
      robotContainer.setPathFollowingTargetPose(pose);
    });
    // Logging callback for the active path, this is sent as a list of poses
    PathPlannerLogging.setLogActivePathCallback(
        poses -> Logger.recordOutput("PathFollowing/activePath", poses.toArray(new Pose2d[0])));

    // Logging of BLine autonomous paths
    FollowPathV2.setDoubleLoggingConsumer(p -> Logger.recordOutput(p.getFirst(), p.getSecond()));
    FollowPathV2.setBooleanLoggingConsumer(p -> Logger.recordOutput(p.getFirst(), p.getSecond()));
    FollowPathV2.setPoseLoggingConsumer(p -> Logger.recordOutput(p.getFirst(), p.getSecond()));
    FollowPathV2.setTranslationListLoggingConsumer(
        p -> Logger.recordOutput(p.getFirst(), p.getSecond()));

    // Start timers
    canInitialErrorTimer.restart();
    canivoreErrorTimer.restart();
    disabledTimer.restart();

    // Start CTRE's signal logger, which must start after the AdvantageKit logger. In simulation, it
    // writes to its default folder. SysId routines for Phoenix devices need its hoot files.
    if (Constants.getMode() != Mode.REPLAY) {
      if (Constants.getMode() == Mode.REAL
          && SignalLogger.setPath(VENDOR_LOG_DIRECTORY) != StatusCode.OK) {
        signalLogErrorAlert.set(true);
      }
      if (SignalLogger.start() != StatusCode.OK) {
        signalLogErrorAlert.set(true);
      }
    }

    // Instantiate our RobotContainer. This will perform all our button bindings, and add the autos
    // and the tuning and characterization routines as opmodes.
    robotContainer = new RobotContainer();

    // Slow the Phoenix devices' status signals that the code doesn't use to reduce CAN bus
    // utilization. This must follow the creation of every subsystem, which creates the devices and
    // exempts the signals that the code uses.
    Phoenix6Util.optimizeBusUtilization();

    // List a single teleop opmode so that the Driver Station has one to select; it won't enable the
    // robot until an opmode is selected for the mode. Teleop doesn't depend on which teleop opmode
    // is selected. Then, show all the opmodes on the Driver Station.
    teleopOpModeId = RobotState.addOpMode(RobotMode.TELEOPERATED, "Teleop");
    RobotState.publishOpModes();

    // create the CANivore bus object
    this.canivoreBus = RobotConfig.getInstance().getCANBus();

    // Due to the nature of how Java works, the first run of a path following command could have a
    // significantly higher delay compared with subsequent runs, as all the classes involved will
    // need to be loaded. To help alleviate this issue, you can run a warmup command in the
    // background when code starts.
    // DO THIS AFTER CONFIGURATION OF YOUR DESIRED PATHFINDER
    // CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  /**
   * This method is called every robot packet, no matter the mode. Use this for items like
   * diagnostics that you want ran during disabled, autonomous, teleop and test.
   *
   * <p>This runs after the mode specific periodic methods, but before LiveWindow and SmartDashboard
   * integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Refresh all Phoenix signals
    LoggedTracer.reset();
    Phoenix6Util.refreshAll();
    LoggedTracer.endPart("PhoenixRefresh");

    /*
     * Runs the Scheduler. This is responsible for polling buttons, adding newly-scheduled commands,
     * running already-scheduled commands, removing finished or interrupted commands, and running
     * subsystem periodic() methods. This must be called from the robot's periodic block in order
     * for anything in the Command-based framework to work.
     */
    CommandScheduler.getInstance().run();
    LoggedTracer.endPart("Commands");

    logReceiverQueueAlert.set(Logger.getReceiverQueueFault());

    // Log CANivore status
    if (Constants.getMode() == Mode.REAL) {
      var canivoreStatus = this.canivoreBus.getStatus();
      Logger.recordOutput("CANivoreStatus/Status", canivoreStatus.Status.getName());
      Logger.recordOutput("CANivoreStatus/Utilization", canivoreStatus.BusUtilization);
      Logger.recordOutput("CANivoreStatus/OffCount", canivoreStatus.BusOffCount);
      Logger.recordOutput("CANivoreStatus/TxFullCount", canivoreStatus.TxFullCount);
      Logger.recordOutput("CANivoreStatus/ReceiveErrorCount", canivoreStatus.REC);
      Logger.recordOutput("CANivoreStatus/TransmitErrorCount", canivoreStatus.TEC);
      if (!canivoreStatus.Status.isOK() || canivoreStatus.REC > 0 || canivoreStatus.TEC > 0) {
        canivoreErrorTimer.restart();
      }
      canivoreErrorAlert.set(
          !canivoreErrorTimer.hasElapsed(CANIVORE_ERROR_TIME_THRESHOLD)
              && canInitialErrorTimer.hasElapsed(CAN_ERROR_TIME_THRESHOLD));
    }

    // Update low battery alert
    if (RobotBase.isEnabled()) {
      disabledTimer.reset();
    }
    double batteryVoltage = RobotController.getBatteryVoltage();
    if (batteryVoltage < LOW_BATTERY_VOLTAGE
        && disabledTimer.hasElapsed(LOW_BATTERY_DISABLED_TIME)) {
      LEDs.getInstance().requestState(LEDs.States.LOW_BATTERY);
      lowBatteryAlert.set(true);
    }

    // JIT alert
    jitAlert.set(Timer.getTimestamp() < 45.0);

    // Print auto duration
    if (autonomousCommand != null && !autonomousCommand.isScheduled() && !autoMessagePrinted) {
      if (RobotBase.isAutonomousEnabled()) {
        System.out.println(
            String.format("*** Auto finished in %.2f secs ***", Timer.getTimestamp() - autoStart));
      } else {
        System.out.println(
            String.format("*** Auto cancelled in %.2f secs ***", Timer.getTimestamp() - autoStart));
      }
      autoMessagePrinted = true;
    }

    robotContainer.periodic();
    // Record cycle time
    LoggedTracer.endPart("RobotPeriodic");
  }

  /** This method is invoked once, when the robot program starts in simulation. */
  @Override
  public void simulationStart() {
    // replaying a log takes the pose and the Driver Station's state from the log
    if (Constants.getMode() != Constants.Mode.SIM) {
      return;
    }

    // start at the Start Point, on the field, rather than at the field's origin
    robotContainer.resetPoseToStartPoint();

    // For a simulation benchmark (./gradlew run -PsimBenchmark), also enable teleop, with nobody
    // at the controls, so that the benchmark measures the code that runs while the robot is
    // enabled; refer to docs/performance.md.
    if (LoopBenchmark.isEnabled()) {
      DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
      DriverStationSim.setOpMode(teleopOpModeId);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
    }
  }

  /** This method is invoked periodically when the robot is in the disabled state. */
  @Override
  public void disabledPeriodic() {
    // check if the operator interface (e.g., joysticks) has changed
    robotContainer.updateOI();

    // check if the alliance color has changed based on the FMS data
    robotContainer.checkAllianceColor();

    // if no auto is selected, then do solid red leds; the Driver Station reports the selected auto
    // only while it is set to autonomous (as it is before a match)
    if (RobotState.isAutonomous()
        && AutonomousCommandsFactory.getInstance()
            .getAutonomousCommand()
            .getName()
            .equals(AutonomousCommandsFactory.DO_NOTHING_AUTO_STR)) {
      LEDs.getInstance().requestState(LEDs.States.NO_AUTO_SELECTED);
      noAutoSelectedAlert.set(true);
    } else {
      noAutoSelectedAlert.set(false);
    }
  }

  /**
   * This method is invoked at the start of the autonomous period. It schedules the autonomous
   * command selected by your {@link RobotContainer} class.
   */
  @Override
  public void autonomousStart() {
    // check if the alliance color has changed based on the FMS data; the current alliance color is
    // not guaranteed to be correct until the start of autonomous
    robotContainer.checkAllianceColor();

    autoStart = Timer.getTimestamp();
    autoMessagePrinted = false;
    autonomousCommand = AutonomousCommandsFactory.getInstance().getAutonomousCommand();

    // schedule the autonomous command
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }

    robotContainer.autonomousStart();
  }

  /** This method is invoked at the start of the teleop period. */
  @Override
  public void teleopStart() {
    /*
     * This makes sure that the autonomous stops running when teleop starts running. If you want the
     * autonomous to continue until interrupted by another command, remove this line or comment it
     * out.
     */
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }

    robotContainer.teleopStart();
  }

  /**
   * This method is invoked at the start of utility mode. It schedules the tuning or
   * characterization routine selected as a utility opmode on the Driver Station. Disabling the
   * robot stops the routine. Selecting another routine while enabled doesn't start it; disable and
   * enable again. SysId routines aren't scheduled here; they run while their buttons are held.
   */
  @Override
  public void utilityStart() {
    Command routine = OpModeCommands.getSelected(RobotMode.UTILITY);
    if (routine != null) {
      CommandScheduler.getInstance().schedule(routine);
    }
  }

  /** This method is invoked periodically in simulation. */
  @Override
  public void simulationPeriodic() {
    // AdvantageKit publishes every loop's outputs to NetworkTables, which sends them every 100 ms
    // unless flushed. Northstar's simulated cameras draw a frame for each robot loop they hear
    // about, so send the outputs every loop.
    if (Constants.SIMULATE_WITH_NORTHSTAR) {
      NetworkTableInstance.getDefault().flush();
    }
  }
}
