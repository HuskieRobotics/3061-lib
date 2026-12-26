package first.robot.commands;

import first.lib.RobotConfig;
import first.lib.swerve_drivetrain.SwerveDrivetrain;
import first.lib.util.LoggedTunableNumber;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * This command, when executed, instructs the drivetrain subsystem to drive based on the specified
 * values from the controller(s) and enabled features. Configurable deadband and power function are
 * applied to the controller inputs. If acceleration limiting is enabled on the drivetrain
 * subsystem, the drivetrain limits the acceleration based on the configurable constraints. This
 * command is designed to be the default command for the drivetrain subsystem.
 *
 * <p>Requires: the Drivetrain subsystem
 *
 * <p>Finished When: never
 *
 * <p>At End: stops the drivetrain
 */
public class TeleopSwerve extends Command {

  private final SwerveDrivetrain drivetrain;
  private final DoubleSupplier translationXSupplier;
  private final DoubleSupplier translationYSupplier;
  private final DoubleSupplier rotationSupplier;
  private final Supplier<Optional<Rotation2d>> angleSupplier;

  private static final double DEADBAND = 0.1;

  private final double maxVelocityMPS = RobotConfig.getInstance().getRobotMaxVelocityMPS();
  private final double maxAngularVelocityRPS =
      RobotConfig.getInstance().getRobotMaxAngularVelocityRPS();
  // static, so that it is created once: a TeleopSwerve is created each time the button bindings are
  // configured (e.g., when the connected joysticks change), and WPILib doesn't publish a second
  // tunable with the same name, which would then ignore the dashboard
  private static final LoggedTunableNumber joystickPower =
      new LoggedTunableNumber("TeleopSwerve/joystickPower", 2.0);

  /**
   * Create a new TeleopSwerve command object.
   *
   * @param drivetrain the drivetrain subsystem instructed by this command
   * @param translationXSupplier the supplier of the translation x value as a percentage of the
   *     maximum velocity as defined by the standard field or robot coordinate system
   * @param translationYSupplier the supplier of the translation y value as a percentage of the
   *     maximum velocity as defined by the standard field or robot coordinate system
   * @param rotationSupplier the supplier of the rotation value as a percentage of the maximum
   *     rotational velocity as defined by the standard field or robot coordinate system
   */
  public TeleopSwerve(
      SwerveDrivetrain drivetrain,
      DoubleSupplier translationXSupplier,
      DoubleSupplier translationYSupplier,
      DoubleSupplier rotationSupplier) {
    this.drivetrain = drivetrain;
    this.translationXSupplier = translationXSupplier;
    this.translationYSupplier = translationYSupplier;
    this.rotationSupplier = rotationSupplier;
    this.angleSupplier = Optional::empty;

    addRequirements(drivetrain);
  }

  /**
   * Create a new TeleopSwerve command object.
   *
   * @param drivetrain the drivetrain subsystem instructed by this command
   * @param translationXSupplier the supplier of the translation x value as a percentage of the
   *     maximum velocity as defined by the standard field or robot coordinate system
   * @param translationYSupplier the supplier of the translation y value as a percentage of the
   *     maximum velocity as defined by the standard field or robot coordinate system
   * @param rotationSupplier the supplier of the rotation value as a percentage of the maximum
   *     rotational velocity as defined by the standard field or robot coordinate system
   */
  public TeleopSwerve(
      SwerveDrivetrain drivetrain,
      DoubleSupplier translationXSupplier,
      DoubleSupplier translationYSupplier,
      DoubleSupplier rotationSupplier,
      Supplier<Optional<Rotation2d>> angleSupplier) {
    this.drivetrain = drivetrain;
    this.translationXSupplier = translationXSupplier;
    this.translationYSupplier = translationYSupplier;
    this.rotationSupplier = rotationSupplier;
    this.angleSupplier = angleSupplier;

    addRequirements(drivetrain);
  }

  /**
   * This method is invoked periodically while this command is scheduled. It calculates the
   * velocities based on the supplied values and enabled features and invokes the drivetrain
   * subsystem's drive method.
   */
  @Override
  public void execute() {

    // apply the deadband and exponential function to make the robot more responsive to small
    // changes in the controller
    Translation2d translationPercentages =
        modifyTranslation(
            translationXSupplier.getAsDouble(),
            translationYSupplier.getAsDouble(),
            joystickPower.get());

    double xVelocityMPS = maxVelocityMPS * translationPercentages.getX();
    double yVelocityMPS = maxVelocityMPS * translationPercentages.getY();
    double rotationalVelocityRPS = 0.0;

    Optional<Rotation2d> potentialAngle = this.angleSupplier.get();
    if (!potentialAngle.isPresent()) {
      double rotationPercentage = modifyAxis(rotationSupplier.getAsDouble(), joystickPower.get());
      rotationalVelocityRPS = maxAngularVelocityRPS * rotationPercentage;
    }

    Logger.recordOutput("TeleopSwerve/xVelocity", xVelocityMPS);
    Logger.recordOutput("TeleopSwerve/yVelocity", yVelocityMPS);
    Logger.recordOutput("TeleopSwerve/rotationalVelocity", rotationalVelocityRPS);

    if (potentialAngle.isPresent()) {
      drivetrain.driveFacingAngle(xVelocityMPS, yVelocityMPS, potentialAngle.get(), true);
    } else {
      drivetrain.drive(
          xVelocityMPS, yVelocityMPS, rotationalVelocityRPS, true, drivetrain.getFieldRelative());
    }
  }

  /**
   * Applies a deadband to the specified value and then raises it to the specified power, while
   * preserving the sign. This method is used on all joystick inputs. This is useful as a non-linear
   * range is more natural for the driver.
   *
   * <p>The power is applied to the magnitude of the value. Math.pow of a negative number to a power
   * that isn't an integer (e.g., 1.5) is NaN, which would command NaN velocities whenever the stick
   * is pushed in the negative direction.
   *
   * @param value the raw controller value
   * @param power the power to which the value should be raised
   * @return the modified value
   */
  public static double modifyAxis(double value, double power) {
    double modifiedValue = deadband(value, DEADBAND);
    modifiedValue = Math.copySign(Math.pow(Math.abs(modifiedValue), power), modifiedValue);
    return modifiedValue;
  }

  /**
   * Applies a deadband and the specified power to how far the translation stick is pushed, keeping
   * the direction in which it is pushed. Shaping the stick's distance from its center, rather than
   * each axis separately, makes the deadband round instead of square, keeps the robot driving in
   * the direction that the stick points, and limits the result to full speed in every direction (a
   * stick pushed diagonally to the corner of its range would otherwise command 1.4 times full
   * speed).
   *
   * @param x the raw controller value for the x direction
   * @param y the raw controller value for the y direction
   * @param power the power to which the stick's distance from its center should be raised
   * @return the modified x and y values, as percentages of full speed, whose length is at most 1
   */
  public static Translation2d modifyTranslation(double x, double y, double power) {
    double distance = Math.hypot(x, y);
    if (distance == 0.0) {
      return Translation2d.ZERO;
    }
    double modifiedDistance = modifyAxis(Math.min(distance, 1.0), power);
    return new Translation2d(x / distance * modifiedDistance, y / distance * modifiedDistance);
  }

  private static double deadband(double value, double deadband) {
    if (Math.abs(value) > deadband) {
      if (value > 0.0) {
        return (value - deadband) / (1.0 - deadband);
      } else {
        return (value + deadband) / (1.0 - deadband);
      }
    } else {
      return 0.0;
    }
  }
}
