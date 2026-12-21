// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

/*
 * Initially from https://github.com/Mechanical-Advantage/RobotCode2022
 */

package first.robot.operator_interface;

import first.robot.Constants;
import first.robot.Constants.RobotType;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.util.Alert;

@java.lang.SuppressWarnings({"java:S3776"})

/**
 * Utility class for selecting the appropriate OI implementations based on the connected joysticks.
 */
public class OISelector {
  private static String[] lastJoystickNames = new String[] {null, null, null, null, null, null};
  private static final Alert noOperatorInterfaceWarning =
      new Alert("noOperatorInterface", "No operator controller(s) connected.", Alert.Level.MEDIUM);
  private static final Alert nonCompetitionOperatorInterfaceWarning =
      new Alert(
          "nonCompetitionOperatorInterface",
          "Non-competition operator controller connected.",
          Alert.Level.MEDIUM);

  private static OperatorInterface oi = null;

  private OISelector() {}

  public static OperatorInterface getOperatorInterface() {
    if (didJoysticksChange()) {
      CommandScheduler.getInstance().getActiveButtonLoop().clear();
      oi = findOperatorInterface();
    }
    return oi;
  }

  /**
   * Returns whether the connected joysticks have changed since the last time this method was
   * called.
   */
  private static boolean didJoysticksChange() {
    boolean joysticksChanged = false;
    for (int port = 0; port < DriverStationBackend.JOYSTICK_PORTS; port++) {
      String name = DriverStationBackend.getJoystickName(port);
      if (!name.equals(lastJoystickNames[port])) {
        lastJoystickNames[port] = name;
        joysticksChanged = true;
      }
    }
    return joysticksChanged;
  }

  /**
   * Instantiates and returns an appropriate OperatorInterface object based on the connected
   * joysticks.
   */
  private static OperatorInterface findOperatorInterface() {
    Integer firstPort = null;
    Integer secondPort = null;
    Integer xBoxPort = null;
    for (int port = 0; port < DriverStationBackend.JOYSTICK_PORTS; port++) {
      if (DriverStationBackend.getJoystickName(port).toLowerCase().contains("xbox")) {
        if (xBoxPort == null) {
          xBoxPort = port;
        }
      } else if (!DriverStationBackend.getJoystickName(port).equals("")) {
        if (firstPort == null) {
          firstPort = port;
        } else if (secondPort == null) {
          secondPort = port;
        }
      }
    }

    if (Constants.getRobot() == RobotType.ROBOT_SIMBOT && xBoxPort != null) {
      // In simulation, use an Xbox controller if one is connected. The simulation numbers its axes
      // and buttons as the new Driver Station does, not as the NI Driver Station, which the robot
      // uses, does. This is chosen by robot type, not by whether the code is simulated, because
      // replaying a robot's log needs the robot's layout.
      noOperatorInterfaceWarning.set(false);
      nonCompetitionOperatorInterfaceWarning.set(false);
      return new SingleHandheldOI(xBoxPort, true);
    } else if (Constants.getRobot() == RobotType.ROBOT_SIMBOT
        || Constants.getRobot() == RobotType.ROBOT_XRP
        || Constants.getRobot() == RobotType.ROBOT_VISION_TEST_PLATFORM
        || Constants.getRobot() == RobotType.ROBOT_NORTHSTAR_TEST_PLATFORM) {
      nonCompetitionOperatorInterfaceWarning.set(false);
      return new SimDualJoysticksOI(0, 1);
    } else if (firstPort != null && secondPort != null && xBoxPort != null) {
      // Full operator console now becomes "competition" due to new use of xbox controller
      noOperatorInterfaceWarning.set(false);
      nonCompetitionOperatorInterfaceWarning.set(false);
      return new FullOperatorConsoleOI(firstPort, secondPort, xBoxPort);
    } else if (firstPort != null && secondPort != null) {
      // Dual joysticks now "non-competition" due to new use of xbox controller
      noOperatorInterfaceWarning.set(false);
      nonCompetitionOperatorInterfaceWarning.set(true);
      return new DualJoysticksOI(firstPort, secondPort);
    } else if (xBoxPort != null) {
      noOperatorInterfaceWarning.set(false);
      nonCompetitionOperatorInterfaceWarning.set(true);
      return new SingleHandheldOI(xBoxPort);
    } else {
      noOperatorInterfaceWarning.set(true);
      nonCompetitionOperatorInterfaceWarning.set(true);
      return new OperatorDashboard();
    }
  }
}
