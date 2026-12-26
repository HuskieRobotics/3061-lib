// Copyright (c) 2023 FRC 254
// https://github.com/Team254/FRC-2023-Public
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.
//
// Adapted for 3061-lib

package first.lib.phoenix6;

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
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.function.BiPredicate;
import java.util.function.Function;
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
   * Invokes the specified CTRE function until it is successful or the number of retries is
   * exceeded. Sets the specified alert if the function fails.
   *
   * @param function CTRE function to invoke
   * @param alert alert to set if the function fails
   * @param numTries number of times to retry the function after its first attempt fails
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
              + (numTries + 1)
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

  // The number of times that applyAndCheckConfiguration tries to apply and verify a configuration
  private static final int CONFIG_TRIES = 5;

  /**
   * What applying and verifying a configuration needs from one Phoenix device: its description for
   * alerts, how to apply its configuration, how to read its configuration back into an empty one,
   * and how to compare two of its configurations. The public applyAndCheckConfiguration methods
   * adapt each kind of device to this, so that every device's configuration is applied and verified
   * by the same code (refer to applyAndVerify).
   *
   * @param <C> the type of the device's configuration
   */
  private record ConfigurableDevice<C>(
      String description,
      Function<C, StatusCode> apply,
      Function<C, StatusCode> refresh,
      Supplier<C> emptyConfig,
      BiPredicate<C, C> isEqual) {}

  private static ConfigurableDevice<TalonFXConfiguration> configurable(TalonFX talon) {
    return new ConfigurableDevice<>(
        "TalonFX [" + talon.getDescription() + "]",
        talon.getConfigurator()::apply,
        talon.getConfigurator()::refresh,
        TalonFXConfiguration::new,
        TalonFXConfigEquality::isEqual);
  }

  private static ConfigurableDevice<CANcoderConfiguration> configurable(CANcoder canCoder) {
    return new ConfigurableDevice<>(
        "CANcoder [" + canCoder.getDeviceID() + "]",
        canCoder.getConfigurator()::apply,
        canCoder.getConfigurator()::refresh,
        CANcoderConfiguration::new,
        CANcoderConfigEquality::isEqual);
  }

  private static ConfigurableDevice<Pigeon2Configuration> configurable(Pigeon2 pigeon) {
    return new ConfigurableDevice<>(
        "Pigeon 2 [" + pigeon.getDeviceID() + "]",
        pigeon.getConfigurator()::apply,
        pigeon.getConfigurator()::refresh,
        Pigeon2Configuration::new,
        Pigeon2ConfigEquality::isEqual);
  }

  private static ConfigurableDevice<CANrangeConfiguration> configurable(CANrange canRange) {
    return new ConfigurableDevice<>(
        "CANrange [" + canRange.getDeviceID() + "]",
        canRange.getConfigurator()::apply,
        canRange.getConfigurator()::refresh,
        CANrangeConfiguration::new,
        CANrangeConfigEquality::isEqual);
  }

  /**
   * Applies the specified configuration to the specified device, reads the device's configuration
   * back, and verifies that it matches. If applying or verifying fails, tries again, up to the
   * specified number of times; each failure sets the specified alert, and the alert stays set if
   * every try fails.
   *
   * @param device the device to which to apply the configuration
   * @param config the configuration to apply
   * @param alert the alert to set if the configuration isn't applied and verified
   * @param numTries the number of times to try to apply and verify the configuration
   * @return true if the configuration was applied and verified, false otherwise
   */
  private static <C> boolean applyAndVerify(
      ConfigurableDevice<C> device, C config, Alert alert, int numTries) {
    for (int i = 0; i < numTries; i++) {
      String attempt = " (attempt " + (i + 1) + " of " + numTries + ")";
      if (!checkErrorAndRetry(() -> device.apply().apply(config), alert)) {
        alert.setText("Failed to apply config for " + device.description() + attempt);
        alert.set(true);
      } else if (readAndVerify(device, config, alert)) {
        // the API says that the configuration was applied, and reading it back confirms it
        return true;
      } else {
        alert.setText("Failed to verify config for " + device.description() + attempt);
        alert.set(true);
      }
    }
    alert.setText(
        "Failed to apply config for " + device.description() + " after " + numTries + " attempts");
    alert.set(true);
    return false;
  }

  /**
   * Reads the configuration from the specified device and verifies that it matches the specified
   * configuration. If the configuration can't be read or doesn't match, sets the specified alert.
   *
   * @param device the device from which to read the configuration
   * @param config the configuration that should have been applied
   * @param alert the alert to set if the configuration can't be read or doesn't match
   * @return true if the configuration was read and matched, false otherwise
   */
  private static <C> boolean readAndVerify(ConfigurableDevice<C> device, C config, Alert alert) {
    C readConfig = device.emptyConfig().get();
    if (!checkErrorAndRetry(() -> device.refresh().apply(readConfig), alert)) {
      alert.setText("Failed to read config for " + device.description());
      alert.set(true);
      return false;
    }
    if (!device.isEqual().test(config, readConfig)) {
      alert.setText("Configuration verification failed for " + device.description());
      alert.set(true);
      return false;
    }
    return true;
  }

  /**
   * Applies the specified configuration to the specified TalonFX, reads the TalonFX's configuration
   * back, and verifies that it matches. If applying or verifying fails, tries again, up to five
   * times; each failure sets the specified alert, and the alert stays set if every try fails.
   *
   * @param talon the TalonFX to which to apply the configuration
   * @param config the configuration to apply
   * @param alert the alert to set if the configuration isn't applied and verified
   * @return true if the configuration was applied and verified, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      TalonFX talon, TalonFXConfiguration config, Alert alert) {
    return applyAndVerify(configurable(talon), config, alert, CONFIG_TRIES);
  }

  /**
   * Applies the specified configuration to the specified CANcoder, reads the CANcoder's
   * configuration back, and verifies that it matches. If applying or verifying fails, tries again,
   * up to five times; each failure sets the specified alert, and the alert stays set if every try
   * fails.
   *
   * @param canCoder the CANcoder to which to apply the configuration
   * @param config the configuration to apply
   * @param alert the alert to set if the configuration isn't applied and verified
   * @return true if the configuration was applied and verified, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      CANcoder canCoder, CANcoderConfiguration config, Alert alert) {
    return applyAndVerify(configurable(canCoder), config, alert, CONFIG_TRIES);
  }

  /**
   * Applies the specified configuration to the specified Pigeon 2, reads the Pigeon 2's
   * configuration back, and verifies that it matches. If applying or verifying fails, tries again,
   * up to five times; each failure sets the specified alert, and the alert stays set if every try
   * fails.
   *
   * @param pigeon the Pigeon 2 to which to apply the configuration
   * @param config the configuration to apply
   * @param alert the alert to set if the configuration isn't applied and verified
   * @return true if the configuration was applied and verified, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      Pigeon2 pigeon, Pigeon2Configuration config, Alert alert) {
    return applyAndVerify(configurable(pigeon), config, alert, CONFIG_TRIES);
  }

  /**
   * Applies the specified configuration to the specified CANrange, reads the CANrange's
   * configuration back, and verifies that it matches. If applying or verifying fails, tries again,
   * up to five times; each failure sets the specified alert, and the alert stays set if every try
   * fails.
   *
   * @param canRange the CANrange to which to apply the configuration
   * @param config the configuration to apply
   * @param alert the alert to set if the configuration isn't applied and verified
   * @return true if the configuration was applied and verified, false otherwise
   */
  public static boolean applyAndCheckConfiguration(
      CANrange canRange, CANrangeConfiguration config, Alert alert) {
    return applyAndVerify(configurable(canRange), config, alert, CONFIG_TRIES);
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

  /**
   * Returns whether the specified CAN bus is a CANivore. Systemcore's own CAN buses are named
   * "can_s0" to "can_s4" (the default bus, "", is "can_s2"), Motioncore's "can_d0" to "can_d19",
   * and SocketCAN interfaces (on Linux, other than Systemcore) are named like "can0"; any other
   * name is a CANivore's name or serial number, or "*" for any CANivore.
   *
   * @param canBus the CAN bus
   * @return whether the CAN bus is a CANivore
   */
  public static boolean isCANivore(CANBus canBus) {
    String name = canBus.getName().toLowerCase(Locale.ROOT);
    return !name.isEmpty() && !name.matches("can(_[sd])?\\d+");
  }

  private static String getBusName(CANBus canBus) {
    return canBus.getName().isEmpty() ? "default" : canBus.getName();
  }
}
