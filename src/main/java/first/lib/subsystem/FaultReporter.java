// derived from FRC Team 3015's AdvancedSubsystem abstract class

package first.lib.subsystem;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.StatusSignalCollection;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import first.lib.energy.EnergyMonitor;
import first.lib.phoenix6.Phoenix6Util;
import first.lib.subsystem.selfcheck.*;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.motor.PWMMotorController;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * The FaultReporter class is a singleton that is used to check for and publish faults related to
 * registered subsystems and registered devices. It checks for faults only when the robot is
 * disabled, every FAULT_CHECK_PERIOD_SECS. Subsystems can register their associated system check
 * command via the registerSystemCheck method. Hardware-specific classes can register their devices
 * via the registerHardware method. All faults are reported via the Alert class. The result of
 * system checks are published to NetworkTables under the "SystemStatus/[subsystemName]" key.
 *
 * <p>Each registered Phoenix device is also registered with {@link Phoenix6Util}, which optimizes
 * its CAN bus utilization (refer to {@link Phoenix6Util#optimizeBusUtilization()}).
 *
 * <p>Each registered Phoenix device also reports whether its own CAN communication is good. That
 * can be bad even while the robot receives the device's frames (e.g., an unstable bus from a wiring
 * problem or a duplicate CAN ID), which matters most during a match; so, unlike the other checks,
 * it is checked in every mode, a few times a second, and published under
 * "SystemStatus/[subsystemName]/[label]/CANGood".
 *
 * <p>On a real robot, each CANivore that a registered Phoenix device is on also has its status
 * checked a few times a second, in every mode: its bus utilization and error counters are published
 * under "CANivoreStatus/[CAN bus name]", and an alert is raised when it reports errors. A CANivore
 * is connected over USB, so AdvantageKit can't see it; AdvantageKit logs Systemcore's own CAN buses
 * (under "SystemStats/Network/CAN[n]").
 *
 * <p>For each registered subsystem, the following keys are published under
 * "SystemStatus/[subsystemName]": <br>
 * - SystemCheck: The system check command that was registered with the FaultReporter <br>
 * - CheckRan: A boolean that indicates whether the system check command has been run <br>
 * - Status: The status of the subsystem, which is either OK, WARNING, or ERROR <br>
 * - SystemOK: A boolean that indicates whether the subsystem is OK
 */
public class FaultReporter {
  public enum SystemStatus {
    OK,
    WARNING,
    ERROR
  }

  private static class SubsystemFaults {
    private List<SubsystemFault> faults = new ArrayList<>();
    private List<Alert> faultAlerts = new ArrayList<>();
    private List<SelfChecking> hardware = new ArrayList<>();
  }

  /** A Phoenix device's report of whether its own CAN communication is good. */
  private static class DeviceCANHealth {
    private final StatusSignal<Boolean> canGood;
    private final String logKey;
    private final Alert alert;
    private final Debouncer badDebouncer =
        new Debouncer(BAD_CAN_DEBOUNCE_SECS, DebounceType.RISING);

    private DeviceCANHealth(String subsystemName, String label, StatusSignal<Boolean> canGood) {
      this.canGood = canGood;
      this.logKey = SYSTEM_STATUS + subsystemName + "/" + label + "/CANGood";
      this.alert =
          new Alert(
              subsystemName + label + "CANGood",
              subsystemName
                  + ": ["
                  + label
                  + "]: the device reports bad CAN communication; check its wiring and for a"
                  + " duplicate CAN ID",
              Alert.Level.HIGH);
    }

    /** Publishes the device's report and updates its alert. Its signal must be refreshed first. */
    private void check() {
      // a device whose report isn't being received is unreachable, which its self-check reports
      boolean received = canGood.getStatus().isOK();
      boolean good = canGood.getValue();
      if (received) {
        Logger.recordOutput(logKey, good);
      }
      alert.set(badDebouncer.calculate(received && !good));
    }
  }

  /** A CANivore's report of its bus utilization and error counters. */
  private static class CANivoreStatus {
    private final CANBus canBus;
    private final String logKey;
    private final Alert alert;
    // the alert stays on until the CANivore hasn't reported an error for this long
    private final Debouncer errorDebouncer =
        new Debouncer(CANIVORE_ERROR_HOLD_SECS, DebounceType.FALLING);
    // started at the first check; errors before the CANivore's devices have booted aren't alerted
    private final Timer sinceFirstCheck = new Timer();
    private boolean checked = false;

    private CANivoreStatus(CANBus canBus) {
      this.canBus = canBus;
      this.logKey = CANIVORE_STATUS + canBus.getName() + "/";
      this.alert =
          new Alert(
              "CANivore" + canBus.getName() + "Error",
              "CANivore " + canBus.getName() + " error detected, robot may not be controllable.",
              Alert.Level.HIGH);
    }

    /** Publishes the CANivore's status and updates its alert. This blocks for up to 1 ms. */
    private void check() {
      if (!checked) {
        checked = true;
        sinceFirstCheck.restart();
      }
      var status = canBus.getStatus();
      Logger.recordOutput(logKey + "Status", status.Status.getName());
      Logger.recordOutput(logKey + "Utilization", status.BusUtilization);
      Logger.recordOutput(logKey + "OffCount", status.BusOffCount);
      Logger.recordOutput(logKey + "TxFullCount", status.TxFullCount);
      Logger.recordOutput(logKey + "ReceiveErrorCount", status.REC);
      Logger.recordOutput(logKey + "TransmitErrorCount", status.TEC);
      boolean error = !status.Status.isOK() || status.REC > 0 || status.TEC > 0;
      alert.set(
          errorDebouncer.calculate(error)
              && sinceFirstCheck.hasElapsed(CANIVORE_STARTUP_GRACE_SECS));
    }
  }

  // how often the devices' CAN health, and the CANivores' status, is checked; the devices send
  // their CAN health at 4 Hz, which Phoenix6Util.optimizeBusUtilization leaves unchanged
  private static final double CAN_CHECK_PERIOD_SECS = 0.25;

  // how often registered devices are checked for faults while the robot is disabled
  private static final double FAULT_CHECK_PERIOD_SECS = 5.0;
  // a device must report bad CAN communication for this long before it is alerted, so that a device
  // that is booting isn't
  private static final double BAD_CAN_DEBOUNCE_SECS = 1.0;
  // a CANivore's error alert stays on until it hasn't reported an error for this long, and isn't
  // raised for errors it reports this soon after it is first checked
  private static final double CANIVORE_ERROR_HOLD_SECS = 0.5;
  private static final double CANIVORE_STARTUP_GRACE_SECS = 0.5;

  private static FaultReporter instance = null;

  private static final String CHECK_RAN = "/CheckRan";
  private static final String SYSTEM_STATUS = "SystemStatus/";
  private static final String CANIVORE_STATUS = "CANivoreStatus/";

  private final Map<String, SubsystemFaults> subsystemsFaults = new HashMap<>();

  private final List<DeviceCANHealth> devicesCANHealth = new ArrayList<>();
  // every device's CAN health signal, refreshed together: from Phoenix 2027, a refresh can span CAN
  // buses (before, Phoenix rejected signals from more than one bus with InvalidNetwork)
  private final StatusSignalCollection canHealthSignals = new StatusSignalCollection();

  // the CANivores that registered devices are on, by CAN bus name
  private final Map<String, CANivoreStatus> canivoresStatus = new HashMap<>();

  private FaultReporter() {
    setupCallbacks();
  }

  /**
   * Returns the FaultReporter singleton. Invoke this method to get a reference to the FaultReporter
   *
   * @return the FaultReporter singleton
   */
  public static FaultReporter getInstance() {
    if (instance == null) {
      instance = new FaultReporter();
    }
    return instance;
  }

  /**
   * Registers a system check command with the FaultReporter for the specified subsystem. The system
   * check command will be wrapped in a command that will record the status of the system check and
   * publish the status to NetworkTables. The system check command will be scheduled when the
   * command is executed via a dashboard such as Shuffleboard or Elastic. The command is located at
   * "SystemStatus/[subsystemName]/SystemCheck" in Network Tables
   *
   * @param subsystemName the name of the subsystem that the system check command checks
   * @param systemCheckCommand the system check command to register
   * @return
   */
  public void registerSystemCheck(
      String subsystemName, Command systemCheckCommand, Trigger systemCheckTrigger) {
    String statusTable = SYSTEM_STATUS + subsystemName;
    SubsystemFaults subsystemFaults =
        subsystemsFaults.getOrDefault(subsystemName, new SubsystemFaults());

    Command wrappedSystemCheckCommand = wrapSystemCheckCommand(subsystemName, systemCheckCommand);
    wrappedSystemCheckCommand.setName(subsystemName + "Check");
    systemCheckTrigger.onTrue(wrappedSystemCheckCommand);
    Logger.recordOutput(statusTable + CHECK_RAN, false);

    subsystemsFaults.put(subsystemName, subsystemFaults);
  }

  public Command getClearAllFaultsCommand() {
    return Commands.runOnce(
            () -> {
              for (Map.Entry<String, SubsystemFaults> entry : subsystemsFaults.entrySet()) {
                SubsystemFaults subsystemFaults = entry.getValue();
                for (SelfChecking device : subsystemFaults.hardware) {
                  device.clearStickyFaults();
                }

                closeAlerts(subsystemFaults);
                subsystemFaults.faults.clear();
              }
            })
        .ignoringDisable(true)
        .withName("ClearAllFaults");
  }

  public Command getCheckForFaultsCommand() {
    return Commands.runOnce(this::checkForFaults)
        .ignoringDisable(true)
        .withName("check for faults");
  }

  private Command wrapSystemCheckCommand(String subsystemName, Command systemCheckCommand) {
    String statusTable = SYSTEM_STATUS + subsystemName;
    return Commands.sequence(
        Commands.runOnce(() -> {
          Logger.recordOutput(statusTable + CHECK_RAN, false);
          clearFaults(subsystemName);
        }),
        systemCheckCommand,
        Commands.runOnce(() -> {
          SubsystemFaults subsystemFaults = subsystemsFaults.get(subsystemName);
          SystemStatus status = getSystemStatus(subsystemFaults.faults);
          Logger.recordOutput(statusTable + "/Status", status.name());
          Logger.recordOutput(statusTable + "/SystemOK", status == SystemStatus.OK);
          Logger.recordOutput(statusTable + CHECK_RAN, true);
        }));
  }

  private void setupCallbacks() {
    CommandScheduler.getInstance()
        .schedule(
            Commands.repeatingSequence(
                    Commands.runOnce(this::checkForFaultsWhenDisabled),
                    Commands.waitSeconds(FAULT_CHECK_PERIOD_SECS))
                .ignoringDisable(true)
                .withName("check for faults when disabled"));
    CommandScheduler.getInstance()
        .schedule(
            Commands.repeatingSequence(
                    Commands.runOnce(this::checkCANHealth),
                    Commands.waitSeconds(CAN_CHECK_PERIOD_SECS))
                .ignoringDisable(true)
                .withName("check CAN health"));
  }

  /**
   * Monitors the specified Phoenix device's report of whether its own CAN communication is good,
   * and, on a real robot, the status of its CAN bus if that is a CANivore.
   *
   * @param subsystemName the name of the subsystem that the device is associated with
   * @param label the label of the device
   * @param canBus the device's CAN bus
   * @param canGood the device's IsDeviceCANGood signal
   */
  private void monitorCANHealth(
      String subsystemName, String label, CANBus canBus, StatusSignal<Boolean> canGood) {
    devicesCANHealth.add(new DeviceCANHealth(subsystemName, label, canGood));
    canHealthSignals.addSignals(canGood);

    if (RobotBase.isReal() && Phoenix6Util.isCANivore(canBus)) {
      canivoresStatus.computeIfAbsent(canBus.getName(), name -> new CANivoreStatus(canBus));
    }
  }

  /**
   * Checks the status of every CANivore that a registered Phoenix device is on, and every
   * registered Phoenix device's report of whether its CAN communication is good.
   */
  private void checkCANHealth() {
    for (CANivoreStatus canivore : canivoresStatus.values()) {
      canivore.check();
    }

    if (devicesCANHealth.isEmpty()) {
      return;
    }
    // don't report errors: an unreachable device is reported by its self-check
    canHealthSignals.refreshAll(false);
    for (DeviceCANHealth device : devicesCANHealth) {
      device.check();
    }
  }

  /**
   * Adds a fault to the FaultReporter for the specified subsystem. This method is invoked by the
   * various SelfChecking subclasses when they detect a failure. An alert will be generated for the
   * fault.
   *
   * @param subsystemName the name of the subsystem that the fault is associated with
   * @param fault the fault to add
   */
  private void addFault(String subsystemName, SubsystemFault fault) {
    SubsystemFaults subsystems = subsystemsFaults.get(subsystemName);
    List<SubsystemFault> subsystemFaults = subsystems.faults;
    List<Alert> subsystemAlerts = subsystems.faultAlerts;
    if (!subsystemFaults.contains(fault)) {
      subsystemFaults.add(fault);

      // an alert's id must be unique (from WPILib 2027, the first argument is the id rather than
      // the group), or only one of a subsystem's faults would be shown
      Alert alert =
          new Alert(
              subsystemName + ": " + fault.description,
              subsystemName + ": " + fault.description,
              fault.isWarning ? Alert.Level.MEDIUM : Alert.Level.HIGH);
      alert.set(true);
      subsystemAlerts.add(alert);
    }
  }

  /**
   * Adds a fault to the FaultReporter for the specified subsystem. This method should be invoked by
   * the system check command for the specified subsystem when it detects a failure during the
   * system check. An alert will be generated for the fault.
   *
   * @param subsystemName the name of the subsystem that the fault is associated with
   * @param description the description of the fault
   * @param isWarning true if the fault is a warning, false if the fault is an error
   */
  public void addFault(String subsystemName, String description, boolean isWarning) {
    this.addFault(subsystemName, new SubsystemFault(description, isWarning));
  }

  /**
   * Adds a fault to the FaultReporter for the specified subsystem. This method should be invoked by
   * the system check command for the specified subsystem when it detects a failure during the
   * system check. An alert will be generated for the fault. Defaults to an error fault.
   *
   * @param subsystemName the name of the subsystem that the fault is associated with
   * @param description the description of the fault
   */
  public void addFault(String subsystemName, String description) {
    this.addFault(subsystemName, description, false);
  }

  /**
   * Returns a list of faults for the specified subsystem. This method is usually invoked within the
   * until decorator of the system check command to interrupt the command if a fault is detected.
   * Refer to the getSystemCheckCommand method in the Subsystem class for an example.
   *
   * @param subsystemName the name of the subsystem to get faults for
   * @return a list of faults for the specified subsystem
   */
  public List<SubsystemFault> getFaults(String subsystemName) {
    return subsystemsFaults.get(subsystemName).faults;
  }

  /**
   * Clears all faults for the specified subsystem. This method is invoked at the start of the
   * subsystem's wrapped system check command to clear all faults before starting the system check.
   *
   * @param subsystemName the name of the subsystem to clear faults for
   */
  private void clearFaults(String subsystemName) {
    SubsystemFaults subsystemFaults = subsystemsFaults.get(subsystemName);
    closeAlerts(subsystemFaults);
    subsystemFaults.faults.clear();
  }

  /**
   * Removes the alerts for the specified subsystem's faults. Each alert is closed rather than only
   * set to inactive: from WPILib 2027, an alert's id must be unique, and creating an alert with the
   * id of one that hasn't been closed throws an AlertException. So, an alert that was only set to
   * inactive would crash the robot program when its fault is reported again (e.g., when the next
   * check for faults finds a fault that is still there).
   *
   * @param subsystemFaults the subsystem's faults
   */
  private static void closeAlerts(SubsystemFaults subsystemFaults) {
    for (Alert alert : subsystemFaults.faultAlerts) {
      alert.set(false);
      alert.close();
    }
    subsystemFaults.faultAlerts.clear();
  }

  /**
   * Returns the system status for the specified subsystem. The system status is determined by the
   * worst fault in the subsystem. If there are no faults, the status is OK. If there are only
   * warnings, the status is WARNING. If there are any errors, the status is ERROR.
   *
   * @param subsystemFaults the list of faults for the subsystem
   * @return the system status for the subsystem
   */
  private SystemStatus getSystemStatus(List<SubsystemFault> subsystemFaults) {
    SystemStatus worstStatus = SystemStatus.OK;

    for (SubsystemFault f : subsystemFaults) {
      if (f.isWarning) {
        if (worstStatus != SystemStatus.ERROR) {
          worstStatus = SystemStatus.WARNING;
        }
      } else {
        worstStatus = SystemStatus.ERROR;
      }
    }
    return worstStatus;
  }

  /**
   * Registers a hardware device with the FaultReporter. This method should be invoked by the
   * hardware-specific subsystem class to register all hardware devices associated with the
   * subsystem. Refer to the configMotor method in the Subsystem class for an example.
   *
   * <p>The motor is also registered with the {@link EnergyMonitor}, which tracks its current,
   * power, and energy as part of a group named after the subsystem.
   *
   * @param subsystemName the name of the subsystem that the hardware device is associated with
   * @param label the label of the hardware device
   * @param phoenixMotor the hardware device to register
   */
  public void registerHardware(String subsystemName, String label, TalonFX phoenixMotor) {
    registerHardware(subsystemName, label, phoenixMotor, subsystemName);
  }

  /**
   * Registers a hardware device with the FaultReporter. This method should be invoked by the
   * hardware-specific subsystem class to register all hardware devices associated with the
   * subsystem. Refer to the configMotor method in the Subsystem class for an example.
   *
   * <p>The motor is also registered with the {@link EnergyMonitor}, which tracks its current,
   * power, and energy as part of the specified group. Specify a group other than the subsystem's
   * name to track a subset of a subsystem's motors separately (e.g., a swerve drivetrain's drive
   * and steer motors).
   *
   * @param subsystemName the name of the subsystem that the hardware device is associated with
   * @param label the label of the hardware device
   * @param phoenixMotor the hardware device to register
   * @param energyGroup the name of the group in which the EnergyMonitor includes this motor
   */
  public void registerHardware(
      String subsystemName, String label, TalonFX phoenixMotor, String energyGroup) {
    SubsystemFaults subsystemFaults =
        subsystemsFaults.getOrDefault(subsystemName, new SubsystemFaults());
    subsystemFaults.hardware.add(new SelfCheckingPhoenixMotor(label, phoenixMotor));
    monitorCANHealth(
        subsystemName, label, phoenixMotor.getNetwork(), phoenixMotor.getIsDeviceCANGood(false));
    subsystemsFaults.put(subsystemName, subsystemFaults);

    Phoenix6Util.registerDevice(phoenixMotor);

    EnergyMonitor.getInstance().registerMotor(energyGroup, phoenixMotor);
  }

  /**
   * Registers a hardware device with the FaultReporter. This method should be invoked by the
   * hardware-specific subsystem class to register all hardware devices associated with the
   * subsystem. Refer to the configMotor method in the Subsystem class for an example.
   *
   * @param subsystemName the name of the subsystem that the hardware device is associated with
   * @param label the label of the hardware device
   * @param pwmMotor the hardware device to register
   */
  public void registerHardware(String subsystemName, String label, PWMMotorController pwmMotor) {
    SubsystemFaults subsystemFaults =
        subsystemsFaults.getOrDefault(subsystemName, new SubsystemFaults());
    subsystemFaults.hardware.add(new SelfCheckingPWMMotor(label, pwmMotor));
    subsystemsFaults.put(subsystemName, subsystemFaults);
  }

  /**
   * Registers a hardware device with the FaultReporter. This method should be invoked by the
   * hardware-specific subsystem class to register all hardware devices associated with the
   * subsystem. Refer to the configMotor method in the Subsystem class for an example.
   *
   * @param subsystemName the name of the subsystem that the hardware device is associated with
   * @param label the label of the hardware device
   * @param pigeon2 the hardware device to register
   */
  public void registerHardware(String subsystemName, String label, Pigeon2 pigeon2) {
    SubsystemFaults subsystemFaults =
        subsystemsFaults.getOrDefault(subsystemName, new SubsystemFaults());
    subsystemFaults.hardware.add(new SelfCheckingPigeon2(label, pigeon2));
    monitorCANHealth(subsystemName, label, pigeon2.getNetwork(), pigeon2.getIsDeviceCANGood(false));
    subsystemsFaults.put(subsystemName, subsystemFaults);

    Phoenix6Util.registerDevice(pigeon2);
  }

  /**
   * Registers a hardware device with the FaultReporter. This method should be invoked by the
   * hardware-specific subsystem class to register all hardware devices associated with the
   * subsystem. Refer to the configMotor method in the Subsystem class for an example.
   *
   * @param subsystemName the name of the subsystem that the hardware device is associated with
   * @param label the label of the hardware device
   * @param canCoder the hardware device to register
   */
  public void registerHardware(String subsystemName, String label, CANcoder canCoder) {
    SubsystemFaults subsystemFaults =
        subsystemsFaults.getOrDefault(subsystemName, new SubsystemFaults());
    subsystemFaults.hardware.add(new SelfCheckingCANCoder(label, canCoder));
    monitorCANHealth(
        subsystemName, label, canCoder.getNetwork(), canCoder.getIsDeviceCANGood(false));
    subsystemsFaults.put(subsystemName, subsystemFaults);

    Phoenix6Util.registerDevice(canCoder);
  }

  /**
   * Registers a hardware device with the FaultReporter. This method should be invoked by the
   * hardware-specific subsystem class to register all hardware devices associated with the
   * subsystem. Refer to the configMotor method in the Subsystem class for an example.
   *
   * @param subsystemName the name of the subsystem that the hardware device is associated with
   * @param label the label of the hardware device
   * @param canCoder the hardware device to register
   */
  public void registerHardware(String subsystemName, String label, CANrange canRange) {
    SubsystemFaults subsystemFaults =
        subsystemsFaults.getOrDefault(subsystemName, new SubsystemFaults());
    subsystemFaults.hardware.add(new SelfCheckingCANRange(label, canRange));
    monitorCANHealth(
        subsystemName, label, canRange.getNetwork(), canRange.getIsDeviceCANGood(false));
    subsystemsFaults.put(subsystemName, subsystemFaults);

    Phoenix6Util.registerDevice(canRange);
  }

  /**
   * Checks for faults in all registered devices when the robot is disabled. This method is
   * scheduled to run every FAULT_CHECK_PERIOD_SECS when the robot is disabled. It checks for faults
   * in all registered devices.
   */
  private void checkForFaultsWhenDisabled() {
    if (RobotState.isDisabled()) {
      checkForFaults();
    }
  }

  /**
   * Checks for faults in all registered devices. This method is invoked by the
   * checkForFaultsWhenDisabled method when the robot is disabled. It iterates through all
   * registered devices and checks for faults.
   */
  public void checkForFaults() {
    for (Map.Entry<String, SubsystemFaults> entry : subsystemsFaults.entrySet()) {
      String subsystemName = entry.getKey();
      SubsystemFaults subsystemFaults = entry.getValue();
      for (SelfChecking device : subsystemFaults.hardware) {
        for (SubsystemFault fault : device.checkForFaults()) {
          addFault(subsystemName, fault);
        }
      }
    }
  }
}
