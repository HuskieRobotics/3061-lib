// Copyright (c) 2023 FRC 254
// https://github.com/Team254/FRC-2023-Public
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.
//
// Adapted for 3061-lib

package first.lib;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignalCollection;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import first.robot.Constants;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.util.Alert;

@java.lang.SuppressWarnings({"java:S112"})
public class Phoenix6Util {

  private Phoenix6Util() {}

  /**
   * Checks the specified status code and sets the specified alert to the specified message if the
   * status code is not OK.
   *
   * @param statusCode status code to check
   * @param message message to set in the alert if the status code is not OK
   * @param alert alert to set if the status code is not OK
   */
  public static void checkError(StatusCode statusCode, String message, Alert alert) {
    if (statusCode != StatusCode.OK) {
      alert.setText(message + " " + statusCode);
      alert.set(true);
    } else {
      alert.set(false);
    }
  }

  /**
   * Invokes the specified CTRE function until it is successful or the number of tries is exceeded.
   * Sets the specified alert if the function fails.
   *
   * @param function CTRE function to invoke
   * @param alert alert to set if the function fails
   * @param numTries number of times to try the function
   * @return true if the function was successful, false otherwise
   */
  public static boolean checkErrorAndRetry(
      Supplier<StatusCode> function, Alert alert, int numTries) {
    StatusCode code = function.get();
    int tries = 0;
    while (code != StatusCode.OK && tries < numTries) {
      alert.setText("Retrying CTRE Device Config " + code.getName());
      alert.set(true);
      code = function.get();
      tries++;
    }
    if (code != StatusCode.OK) {
      alert.setText(
          "Failed to execute phoenix 6 api call after "
              + numTries
              + " attempts. "
              + code.getDescription());
      alert.set(true);
      return false;
    }
    alert.set(false);
    return true;
  }

  /**
   * Checks the specified status code and throws an exception with the specified message of it is
   * not OK.
   *
   * @param statusCode status code to check
   * @param message message to include with the exception if the status code is not OK
   */
  public static void checkErrorWithThrow(StatusCode statusCode, String message) {
    if (statusCode != StatusCode.OK) {
      throw new RuntimeException(message + " " + statusCode);
    }
  }

  /**
   * Invokes the specified CTRE function until it is successful or five tries are exceeded.
   *
   * @param function CTRE function to invoke
   * @param alert Alert to set if the function fails
   * @return true if the function was successful, false otherwise
   */
  public static boolean checkErrorAndRetry(Supplier<StatusCode> function, Alert alert) {
    return checkErrorAndRetry(function, alert, 5);
  }

  /**
   * Applies the specified configuration to the specified TalonFX and checks that the configuration
   * was applied successfully. If not, retries the specified number of tries; eventually, setting
   * the specified alert if the number of tries is exceeded.
   *
   * @param talon TalonFX to which to apply the configuration
   * @param config TalonFX configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @param numTries number of times to try to apply the configuration
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      TalonFX talon, TalonFXConfiguration config, Alert alert, int numTries) {
    for (int i = 0; i < numTries; i++) {
      if (checkErrorAndRetry(() -> talon.getConfigurator().apply(config), alert)) {
        // API says we applied config, lets make sure it's right
        if (readAndVerifyConfiguration(talon, config, alert)) {
          return true;
        } else {
          alert.setText(
              "Failed to verify config for talon ["
                  + talon.getDescription()
                  + "] (attempt "
                  + (i + 1)
                  + " of "
                  + numTries
                  + ")");
          alert.set(true);
        }
      } else {
        alert.setText(
            "Failed to apply config for talon ["
                + talon.getDescription()
                + "] (attempt "
                + (i + 1)
                + " of "
                + numTries
                + ")");
        alert.set(true);
      }
    }
    alert.setText("Failed to apply config for talon after " + numTries + " attempts");
    alert.set(true);
    return false;
  }

  /**
   * Reads the configuration from the specified TalonFX and verifies that it matches the specified
   * configuration. If the configuration does not match, sets the specified alert.
   *
   * @param talon TalonFX from which to read the configuration
   * @param config TalonFX configuration to verify
   * @param alert alert to set if the configuration does not match
   * @return true if the configuration was read and matched, false otherwise
   */
  public static boolean readAndVerifyConfiguration(
      TalonFX talon, TalonFXConfiguration config, Alert alert) {
    TalonFXConfiguration readConfig = new TalonFXConfiguration();
    if (!checkErrorAndRetry(() -> talon.getConfigurator().refresh(readConfig), alert)) {
      // could not get config!
      alert.setText("Failed to read config for talon [" + talon.getDescription() + "]");
      alert.set(true);
      return false;
    } else if (!TalonFXConfigEquality.isEqual(config, readConfig)) {
      // configs did not match
      alert.setText("Configuration verification failed for talon [" + talon.getDescription() + "]");
      alert.set(true);
      return false;
    } else {
      // configs read and match, Talon OK
      return true;
    }
  }

  /**
   * Applies the specified configuration to the specified TalonFX and checks that the configuration
   * was applied successfully. If not, retries five times; eventually, setting the specified alert
   * if the number of tries is exceeded.
   *
   * @param talon TalonFX to which to apply the configuration
   * @param config TalonFX configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      TalonFX talon, TalonFXConfiguration config, Alert alert) {
    return applyAndCheckConfiguration(talon, config, alert, 5);
  }

  /**
   * Applies the specified configuration to the specified CANcoder and checks that the configuration
   * was applied successfully. If not, retries the specified number of tries; eventually, setting
   * the specified alert if the number of tries is exceeded.
   *
   * @param canCoder CANcoder to which to apply the configuration
   * @param config CANcoder configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @param numTries number of times to try to apply the configuration
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      CANcoder canCoder, CANcoderConfiguration config, Alert alert, int numTries) {
    for (int i = 0; i < numTries; i++) {
      if (checkErrorAndRetry(() -> canCoder.getConfigurator().apply(config), alert)) {
        // API says we applied config, lets make sure it's right
        if (readAndVerifyConfiguration(canCoder, config, alert)) {
          return true;
        } else {
          alert.setText(
              "Failed to verify config for CANcoder ["
                  + canCoder.getDeviceID()
                  + "] (attempt "
                  + (i + 1)
                  + " of "
                  + numTries
                  + ")");
          alert.set(true);
        }
      } else {
        alert.setText(
            "Failed to apply config for CANcoder ["
                + canCoder.getDeviceID()
                + "] (attempt "
                + (i + 1)
                + " of "
                + numTries
                + ")");
        alert.set(true);
      }
    }
    alert.setText("Failed to apply config for CANcoder after " + numTries + " attempts");
    alert.set(true);
    return false;
  }

  /**
   * Reads the configuration from the specified CANcoder and verifies that it matches the specified
   * configuration. If the configuration does not match, sets the specified alert.
   *
   * @param canCoder CANcoder to which to apply the configuration
   * @param config CANcoder configuration to apply
   * @param alert alert to set if the configuration does not match
   * @return true if the configuration was read and matched, false otherwise
   */
  public static boolean readAndVerifyConfiguration(
      CANcoder canCoder, CANcoderConfiguration config, Alert alert) {
    CANcoderConfiguration readConfig = new CANcoderConfiguration();
    if (!checkErrorAndRetry(() -> canCoder.getConfigurator().refresh(readConfig), alert)) {
      // could not get config!
      alert.setText("Failed to read config for CANcoder [" + canCoder.getDeviceID() + "]");
      alert.set(true);
      return false;
    } else if (!CANcoderConfigEquality.isEqual(config, readConfig)) {
      // configs did not match
      alert.setText(
          "Configuration verification failed for CANcoder [" + canCoder.getDeviceID() + "]");
      alert.set(true);
      return false;
    } else {
      // configs read and match, Talon OK
      return true;
    }
  }

  /**
   * Applies the specified configuration to the specified CANcoder and checks that the configuration
   * was applied successfully. If not, retries five times; eventually, setting the specified alert
   * if the number of tries is exceeded.
   *
   * @param canCoder CANcoder to which to apply the configuration
   * @param config CANcoder configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      CANcoder canCoder, CANcoderConfiguration config, Alert alert) {
    return applyAndCheckConfiguration(canCoder, config, alert, 5);
  }

  /**
   * Applies the specified configuration to the specified Pigeon 2 and checks that the configuration
   * was applied successfully. If not, retries the specified number of tries; eventually, setting
   * the specified alert if the number of tries is exceeded.
   *
   * @param pigeon Pigeon 2 to which to apply the configuration
   * @param config Pigeon 2 configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @param numTries number of times to try to apply the configuration
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      Pigeon2 pigeon, Pigeon2Configuration config, Alert alert, int numTries) {
    for (int i = 0; i < numTries; i++) {
      if (checkErrorAndRetry(() -> pigeon.getConfigurator().apply(config), alert)) {
        // API says we applied config, lets make sure it's right
        if (readAndVerifyConfiguration(pigeon, config, alert)) {
          return true;
        } else {
          alert.setText(
              "Failed to verify config for Pigeon 2 ["
                  + pigeon.getDeviceID()
                  + "] (attempt "
                  + (i + 1)
                  + " of "
                  + numTries
                  + ")");
          alert.set(true);
        }
      } else {
        alert.setText(
            "Failed to apply config for Pigeon 2 ["
                + pigeon.getDeviceID()
                + "] (attempt "
                + (i + 1)
                + " of "
                + numTries
                + ")");
        alert.set(true);
      }
    }
    alert.setText("Failed to apply config for Pigeon 2 after " + numTries + " attempts");
    alert.set(true);
    return false;
  }

  /**
   * Reads the configuration from the specified Pigeon 2 and verifies that it matches the specified
   * configuration. If the configuration does not match, sets the specified alert.
   *
   * @param pigeon Pigeon 2 from which to read the configuration
   * @param config Pigeon 2 configuration that should have been applied
   * @param alert alert to set if the configuration does not match
   * @return true if the configuration was read and matched, false otherwise
   */
  public static boolean readAndVerifyConfiguration(
      Pigeon2 pigeon, Pigeon2Configuration config, Alert alert) {
    Pigeon2Configuration readConfig = new Pigeon2Configuration();
    if (!checkErrorAndRetry(() -> pigeon.getConfigurator().refresh(readConfig), alert)) {
      alert.setText("Failed to read config for Pigeon 2 [" + pigeon.getDeviceID() + "]");
      alert.set(true);
      return false;
    } else if (!Pigeon2ConfigEquality.isEqual(config, readConfig)) {
      alert.setText(
          "Configuration verification failed for Pigeon 2 [" + pigeon.getDeviceID() + "]");
      alert.set(true);
      return false;
    } else {
      return true;
    }
  }

  /**
   * Applies the specified configuration to the specified Pigeon 2 and checks that the configuration
   * was applied successfully. If not, retries five times; eventually, setting the specified alert
   * if the number of tries is exceeded.
   *
   * @param pigeon Pigeon 2 to which to apply the configuration
   * @param config Pigeon 2 configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      Pigeon2 pigeon, Pigeon2Configuration config, Alert alert) {
    return applyAndCheckConfiguration(pigeon, config, alert, 5);
  }

  /**
   * Applies the specified configuration to the specified CANrange and checks that the configuration
   * was applied successfully. If not, retries the specified number of tries; eventually, setting
   * the specified alert if the number of tries is exceeded.
   *
   * @param canRange CANrange to which to apply the configuration
   * @param config CANrange configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @param numTries number of times to try to apply the configuration
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      CANrange canRange, CANrangeConfiguration config, Alert alert, int numTries) {
    for (int i = 0; i < numTries; i++) {
      if (checkErrorAndRetry(() -> canRange.getConfigurator().apply(config), alert)) {
        // API says we applied config, lets make sure it's right
        if (readAndVerifyConfiguration(canRange, config, alert)) {
          return true;
        } else {
          alert.setText(
              "Failed to verify config for CANrange ["
                  + canRange.getDeviceID()
                  + "] (attempt "
                  + (i + 1)
                  + " of "
                  + numTries
                  + ")");
          alert.set(true);
        }
      } else {
        alert.setText(
            "Failed to apply config for CANcoder ["
                + canRange.getDeviceID()
                + "] (attempt "
                + (i + 1)
                + " of "
                + numTries
                + ")");
        alert.set(true);
      }
    }
    alert.setText("Failed to apply config for CANrange after " + numTries + " attempts");
    alert.set(true);
    return false;
  }

  /**
   * Reads the configuration from the specified CANrange and verifies that it matches the specified
   * configuration. If the configuration does not match, sets the specified alert.
   *
   * @param canRange CANrange to which to apply the configuration
   * @param config CANrange configuration to apply
   * @param alert alert to set if the configuration does not match
   * @return true if the configuration was read and matched, false otherwise
   */
  public static boolean readAndVerifyConfiguration(
      CANrange canRange, CANrangeConfiguration config, Alert alert) {
    CANrangeConfiguration readConfig = new CANrangeConfiguration();
    if (!checkErrorAndRetry(() -> canRange.getConfigurator().refresh(readConfig), alert)) {
      // could not get config!
      alert.setText("Failed to read config for CANrange [" + canRange.getDeviceID() + "]");
      alert.set(true);
      return false;
    } else if (!CANrangeConfigEquality.isEqual(config, readConfig)) {
      // configs did not match
      alert.setText(
          "Configuration verification failed for CANrange [" + canRange.getDeviceID() + "]");
      alert.set(true);
      return false;
    } else {
      // configs read and match, Talon OK
      return true;
    }
  }

  /**
   * Applies the specified configuration to the specified CANrange and checks that the configuration
   * was applied successfully. If not, retries five times; eventually, setting the specified alert
   * if the number of tries is exceeded.
   *
   * @param canRange CANrange to which to apply the configuration
   * @param config CANrange configuration to apply
   * @param alert alert to set if the configuration is not applied successfully
   * @return true if the configuration was applied successfully, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      CANrange canRange, CANrangeConfiguration config, Alert alert) {
    return applyAndCheckConfiguration(canRange, config, alert, 5);
  }

  // Copyright (c) 2025 FRC 6328
  // http://github.com/Mechanical-Advantage
  //
  // Use of this source code is governed by an MIT-style
  // license that can be found in the LICENSE file at
  // the root directory of this project.

  // signals for synchronized refresh, grouped by CAN bus, and an alert for each bus
  private static final Map<CANBus, StatusSignalCollection> signalsByBus = new LinkedHashMap<>();
  private static final Map<CANBus, Alert> refreshAlertsByBus = new HashMap<>();

  /**
   * Registers a set of signals for synchronized refresh. The registered signals are refreshed
   * together, in one batch per CAN bus, by {@link #refreshAll()}.
   *
   * <p>Since the registered signals are read every robot loop, they are also exempted from {@link
   * #optimizeBusUtilization()} via {@link #exemptFromOptimization(BaseStatusSignal...)}.
   *
   * @param canBus the CAN bus of the devices that the signals are from (e.g., {@code
   *     motor.getNetwork()})
   * @param signals the signals to register
   */
  public static void registerSignals(CANBus canBus, BaseStatusSignal... signals) {
    signalsByBus
        .computeIfAbsent(
            canBus,
            bus -> {
              refreshAlertsByBus.put(
                  bus, new Alert(getBusName(bus) + "SignalsRefresh", "", Alert.Level.HIGH));
              return new StatusSignalCollection();
            })
        .addSignals(signals);

    exemptFromOptimization(signals);
  }

  /** Refreshes all registered signals, one batch per CAN bus. */
  public static void refreshAll() {
    for (Map.Entry<CANBus, StatusSignalCollection> entry : signalsByBus.entrySet()) {
      checkError(
          entry.getValue().refreshAll(),
          "failed to refresh signals on CAN bus " + getBusName(entry.getKey()) + ":",
          refreshAlertsByBus.get(entry.getKey()));
    }
  }

  // a signal that is read every robot loop must be updated at least this often to not be stale
  private static final double LOOP_FREQUENCY_HZ = 1.0 / Constants.LOOP_PERIOD_SECS;

  // the devices whose status signals are optimized by optimizeBusUtilization
  private static final Set<ParentDevice> devices = new LinkedHashSet<>();

  /**
   * Exempts the specified signals from {@link #optimizeBusUtilization()} and ensures that each is
   * updated at least once per robot loop. Each signal's update frequency is explicitly set to the
   * greater of its current update frequency and the robot loop's frequency. Therefore, a signal's
   * update frequency is never reduced (e.g., the signals that CTRE's swerve drivetrain updates at
   * the odometry frequency remain at that frequency).
   *
   * <p>Signals registered via {@link #registerSignals(CANBus, BaseStatusSignal...)} are exempted
   * automatically. Exempt any other signal that must stay at its full rate: one that is read
   * without being registered, one that another device uses (e.g., the position and velocity of a
   * CANcoder fused with a TalonFX, or the output signal of a leader that a TalonFX follows), or one
   * that is analyzed from the hoot log (e.g., for SysId).
   *
   * @param signals the signals to exempt
   */
  public static void exemptFromOptimization(BaseStatusSignal... signals) {
    exemptFromOptimization(LOOP_FREQUENCY_HZ, signals);
  }

  /**
   * Exempts the specified signals from {@link #optimizeBusUtilization()} and ensures that each is
   * updated at least at the specified frequency. Each signal's update frequency is explicitly set
   * to the greater of its current update frequency and the specified frequency.
   *
   * @param minimumFrequencyHz the minimum update frequency of each signal, in Hz
   * @param signals the signals to exempt
   */
  public static void exemptFromOptimization(
      double minimumFrequencyHz, BaseStatusSignal... signals) {
    // group the signals by their update frequency to set each group's frequency in a single call
    Map<Double, List<BaseStatusSignal>> signalsByFrequency = new HashMap<>();
    for (BaseStatusSignal signal : signals) {
      double frequencyHz = Math.max(signal.getAppliedUpdateFrequency(), minimumFrequencyHz);
      signalsByFrequency.computeIfAbsent(frequencyHz, f -> new ArrayList<>()).add(signal);
    }
    for (Map.Entry<Double, List<BaseStatusSignal>> entry : signalsByFrequency.entrySet()) {
      BaseStatusSignal.setUpdateFrequencyForAll(entry.getKey(), entry.getValue());
    }
  }

  /**
   * Registers a device whose status signals will be optimized by {@link #optimizeBusUtilization()}.
   * {@link first.lib.subsystem.FaultReporter} registers each Phoenix device that is registered with
   * it; so, subsystems don't need to invoke this method directly.
   *
   * @param device the device to register
   */
  public static void registerDevice(ParentDevice device) {
    devices.add(device);
  }

  /**
   * Reduces the CAN bus utilization of every registered device by slowing each of its status
   * signals that hasn't been exempted from optimization to 4 Hz, the default that CTRE chose so
   * that the signals are still recorded in hoot logs. Without optimization, Phoenix devices on a
   * CAN FD bus (e.g., a CANivore) send every status signal at 100 Hz, whether or not it is used.
   * Invoke this method once, after every subsystem has been created.
   *
   * <p>A device keeps its optimized update frequencies until it is power-cycled. Not optimizing
   * (e.g., in tuning mode) would therefore leave a device optimized by previously deployed code.
   * Instead, this method always optimizes; subsystems exempt the signals that they need in tuning
   * mode (e.g., the closed-loop reference and error, and the signals that SysId analyzes).
   */
  public static void optimizeBusUtilization() {
    checkError(
        ParentDevice.optimizeBusUtilizationForAll(devices.toArray(new ParentDevice[0])),
        "failed to optimize CAN bus utilization:",
        new Alert("optimizeBusUtilization", "", Alert.Level.HIGH));
  }

  private static String getBusName(CANBus canBus) {
    return canBus.getName().isEmpty() ? "default" : canBus.getName();
  }
}
