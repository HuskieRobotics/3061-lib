package first.lib.util;

import java.util.EnumMap;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.RobotMode;

/**
 * Lists commands as opmodes on the Driver Station, so that autos and utility routines (e.g., tuning
 * and characterization) are selected there instead of on a dashboard. Each command is added to the
 * list of opmodes for its robot mode, and Robot schedules the selected opmode's command when that
 * mode is enabled.
 *
 * <p>Every opmode must be added before Robot's constructor calls {@link
 * RobotState#publishOpModes()}. Names must be unique within a robot mode; adding a name a second
 * time throws an IllegalArgumentException.
 *
 * <p>AdvantageKit logs and replays the id of the selected opmode, which is computed from the
 * opmode's robot mode and name, so a replay runs the same command.
 */
public final class OpModeCommands {
  private static final Map<RobotMode, Map<Long, Command>> commands = new EnumMap<>(RobotMode.class);

  private OpModeCommands() {}

  /**
   * Adds an ungrouped opmode that runs the specified command.
   *
   * @param mode the robot mode in which the opmode is listed and runs
   * @param name the name shown on the Driver Station
   * @param command the command to run when the opmode is selected and the robot is enabled
   */
  public static void add(RobotMode mode, String name, Command command) {
    add(mode, "", name, command);
  }

  /**
   * Adds an opmode that runs the specified command.
   *
   * @param mode the robot mode in which the opmode is listed and runs
   * @param group the group under which the Driver Station lists the opmode
   * @param name the name shown on the Driver Station
   * @param command the command to run when the opmode is selected and the robot is enabled
   */
  public static void add(RobotMode mode, String group, String name, Command command) {
    long id = RobotState.addOpMode(mode, name, group);
    commands.computeIfAbsent(mode, m -> new HashMap<>()).put(id, command);
  }

  /**
   * Returns the command for the opmode selected on the Driver Station. The Driver Station reports
   * the selected opmode for the robot mode that it is set to, even while the robot is disabled.
   *
   * @param mode the robot mode of the opmodes to consider
   * @return the selected opmode's command, or null if the selected opmode wasn't added here for the
   *     specified robot mode
   */
  public static Command getSelected(RobotMode mode) {
    return commands.getOrDefault(mode, Map.of()).get(RobotState.getOpModeId());
  }
}
