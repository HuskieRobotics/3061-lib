package first.lib.util;

import static first.robot.Constants.TUNING_MODE;

import java.util.HashMap;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.SelectCommand;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.RobotMode;

/**
 * Singleton class to manage SysId routines for dynamic and quasistatic testing. Each subsystem that
 * needs to be characterized registers its SysId routines with this class, which lists each routine
 * as a utility opmode on the Driver Station. Select a routine there, enable in utility mode, and
 * hold the operator interface's SysId buttons to run its dynamic and quasistatic tests.
 *
 * <p>The routines are only listed in tuning mode. SysId analyzes the signals in the hoot log, and,
 * outside of tuning mode, CAN bus utilization optimization slows the signals that the code doesn't
 * read to 4 Hz (refer to {@link first.lib.phoenix6.Phoenix6Util#optimizeBusUtilization()}).
 */
public class SysIdRoutineChooser {

  private static final SysIdRoutineChooser instance = new SysIdRoutineChooser();

  // the group under which the Driver Station lists the SysId utility opmodes
  private static final String OPMODE_GROUP = "SysId";

  // each map is keyed by the id of the routine's utility opmode
  private Map<Long, Command> dynamicForwardRoutines = new HashMap<>();
  private Map<Long, Command> dynamicReverseRoutines = new HashMap<>();
  private Map<Long, Command> quasistaticForwardRoutines = new HashMap<>();
  private Map<Long, Command> quasistaticReverseRoutines = new HashMap<>();
  private Command dynamicForwardSelectorCommand = null;
  private Command dynamicBackupSelectorCommand = null;
  private Command quasistaticForwardSelectorCommand = null;
  private Command quasistaticBackwardSelectorCommand = null;

  private SysIdRoutineChooser() {}

  public static SysIdRoutineChooser getInstance() {
    return instance;
  }

  public void addOption(String name, SysIdRoutine sysIdRoutine) {
    if (!TUNING_MODE) {
      return;
    }

    long id = RobotState.addOpMode(RobotMode.UTILITY, name, OPMODE_GROUP);
    dynamicForwardRoutines.put(id, sysIdRoutine.dynamic(Direction.FORWARD));
    dynamicReverseRoutines.put(id, sysIdRoutine.dynamic(Direction.REVERSE));
    quasistaticForwardRoutines.put(id, sysIdRoutine.quasistatic(Direction.FORWARD));
    quasistaticReverseRoutines.put(id, sysIdRoutine.quasistatic(Direction.REVERSE));
  }

  public Command getDynamicForward() {
    if (dynamicForwardSelectorCommand == null) {
      dynamicForwardSelectorCommand =
          new SelectCommand<>(this.dynamicForwardRoutines, RobotState::getOpModeId);
    }
    return dynamicForwardSelectorCommand;
  }

  public Command getDynamicReverse() {
    if (dynamicBackupSelectorCommand == null) {
      dynamicBackupSelectorCommand =
          new SelectCommand<>(this.dynamicReverseRoutines, RobotState::getOpModeId);
    }

    return dynamicBackupSelectorCommand;
  }

  public Command getQuasistaticForward() {
    if (quasistaticForwardSelectorCommand == null) {
      quasistaticForwardSelectorCommand =
          new SelectCommand<>(this.quasistaticForwardRoutines, RobotState::getOpModeId);
    }

    return quasistaticForwardSelectorCommand;
  }

  public Command getQuasistaticReverse() {
    if (quasistaticBackwardSelectorCommand == null) {
      quasistaticBackwardSelectorCommand =
          new SelectCommand<>(this.quasistaticReverseRoutines, RobotState::getOpModeId);
    }
    return quasistaticBackwardSelectorCommand;
  }
}
