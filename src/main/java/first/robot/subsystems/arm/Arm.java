package first.robot.subsystems.arm;

import static first.robot.subsystems.arm.ArmConstants.*;
import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.SignalLogger;
import first.lib.subsystem.FaultReporter;
import first.lib.util.LoggedTracer;
import first.lib.util.LoggedTunableNumber;
import first.lib.util.MathUtils;
import first.lib.util.SysIdRoutineChooser;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.util.UnitConversions;

/**
 * Example subsystem for controlling the rotation of an arm mechanism.
 *
 * <p>WARNING: This code is for example purposes only. It will not work with a physical arm
 * mechanism without changes. While it is derived from Huskie Robotics 2024 shooter pivot, it has
 * been simplified to highlight select best practices.
 *
 * <p>This example illustrates the following features:
 *
 * <ul>
 *   <li>Use of a remote sensor (CANCoder) to measure the angle of the arm
 *   <li>AdvantageKit support for logging and replay
 *   <li>Use of a debouncer to determine if the arm is at a setpoint
 *   <li>Use of logged tunable numbers for manual control and testing
 *   <li>Use of a simulation class to model the arm's behavior in simulation and provide
 *       visualization
 *   <li>Use of a SysIdRoutine to perform system identification
 *   <li>Use of a system check command to verify the arm's functionality
 *   <li>Use of a fault reporter to report issues with the arm's angle
 * </ul>
 */
public class Arm extends SubsystemBase {
  // all subsystems receive a reference to their IO implementation when constructed
  private ArmIO io;

  // all subsystems create the AutoLogged version of their IO inputs class
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();

  // When initially testing a mechanism, it is best to manually provide a voltage or current to
  // verify the mechanical functionality. At times, this can be done via Phoenix Tuner. However,
  // when multiple motors are involved, that is not possible. Using a tunables to enable testing
  // mode and, for the arm, specifying voltage or positions is convenient. This feature is also an
  // efficient approach when, for example, empirically tuning the angle for different distances when
  // shooting a game piece.
  private final LoggedTunableNumber testingMode = new LoggedTunableNumber("Arm/TestingMode", 0);
  private final LoggedTunableNumber angleManualControlVoltage =
      new LoggedTunableNumber("Arm/ManualControlVoltage", ANGLE_MOTOR_MANUAL_CONTROL_VOLTAGE);
  private final LoggedTunableNumber pivotAngleDegrees =
      new LoggedTunableNumber(
          "Arm/AngleDegrees", UnitConversions.rotationsToDegrees(LOWER_ANGLE_LIMIT_ROTATIONS));

  private final Debouncer atSetpointDebouncer = new Debouncer(0.1);

  // The SysId routine is used to characterize the mechanism. The ramp rate and step voltage
  // specified in the configuration often needs to be adjusted based on the physical mechanism
  // (e.g., an arm can only pivot so far) to ensure the mechanism can be characterized within
  // its range of motion.
  private final SysIdRoutine sysIdRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(0.5).per(Second), // override default ramp rate (1 V/s)
              Volts.of(2.0), // override default step voltage (7 V)
              null, // use default timeout (10 s)
              state -> SignalLogger.writeString("SysId_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> io.setAngleMotorVoltage(output.in(Volts)), null, this));

  public Arm(ArmIO io) {
    this.io = io;

    // Register this subsystem's SysId routine with the SysIdRoutineChooser. This lists the
    // routine as a utility opmode on the Driver Station.
    SysIdRoutineChooser.getInstance().addOption("Arm Voltage", sysIdRoutine);
  }

  @Override
  public void periodic() {
    // the first step in periodic is to update the inputs from the IO implementation.
    io.updateInputs(inputs);

    // the next step is to log the inputs to the AdvantageKit logger.
    Logger.processInputs(SUBSYSTEM_NAME, inputs);

    // If the testing mode is enabled, set either the pivot angle (if not zero) or apply the
    // specified voltage (if not zero).
    if (testingMode.get() == 1) {
      if (pivotAngleDegrees.get() != 0) {
        io.setAngleRotations(UnitConversions.degreesToRotations(pivotAngleDegrees.get()));
      } else if (angleManualControlVoltage.get() != 0) {
        io.setAngleMotorVoltage(angleManualControlVoltage.get());
      }
    }

    // Log how long this subsystem takes to execute its periodic method.
    // This is useful for debugging performance issues.
    LoggedTracer.endPart("Arm");
  }

  // While we cannot use subtypes of Measure in the inputs class due to logging limitations, we do
  // strive to use them (e.g., Angle) throughout the rest of the code to mitigate bugs due to unit
  // mismatches.
  public void setAngleRotations(double angleRotations) {
    io.setAngleRotations(angleRotations);
  }

  public boolean isAngleAtSetpoint() {
    // This method uses a debouncer to determine if the arm is at the setpoint angle.
    // The angle is considered at the setpoint if the angle is within tolerance for the period
    // specified when constructing the debouncer (e.g., 0.1 seconds or 5 loop iterations).
    return atSetpointDebouncer.calculate(
        MathUtils.isNear(
            inputs.angleMotorReferenceAngleRotations,
            inputs.positionRotations,
            ANGLE_TOLERANCE_ROTATIONS));
  }

  public Command getSystemCheckCommand() {
    // A subsystem's system check command is used to verify the functionality of the subsystem. It
    // should perform a sequence of commands (usually encapsulated in another method). The command
    // should always be decorated with an `until` condition that checks for faults in the subsystem
    // and an `andThen` condition that sets the subsystem to a safe state. This ensures that if any
    // faults are detected, the test will stop and the subsystem is always left in a safe state.
    return Commands.sequence(
            getPresetCheckCommand(UnitConversions.degreesToRotations(20.0)),
            getPresetCheckCommand(UnitConversions.degreesToRotations(40.0)),
            getPresetCheckCommand(UnitConversions.degreesToRotations(50.0)),
            getPresetCheckCommand(UnitConversions.degreesToRotations(70.0)))
        .andThen(Commands.runOnce(() -> io.setAngleRotations(LOWER_ANGLE_LIMIT_ROTATIONS)));
  }

  private Command getPresetCheckCommand(double targetPositionRotations) {
    return Commands.sequence(
        Commands.runOnce(() -> this.setAngleRotations(targetPositionRotations)),
        Commands.waitSeconds(2.0),
        Commands.runOnce(() -> this.checkAngleRotations(targetPositionRotations)));
  }

  private void checkAngleRotations(double targetPositionRotations) {
    // a fault if the arm didn't reach the target angle
    if (!MathUtils.isNear(
        this.inputs.positionRotations, targetPositionRotations, ANGLE_TOLERANCE_ROTATIONS)) {
      FaultReporter.getInstance()
          .addFault(
              SUBSYSTEM_NAME,
              "Arm angle is out of tolerance, should be "
                  + targetPositionRotations
                  + " but is "
                  + this.inputs.positionRotations);
    }
  }
}
