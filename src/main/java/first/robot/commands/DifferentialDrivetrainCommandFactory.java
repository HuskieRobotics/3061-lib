package first.robot.commands;

import first.lib.differential_drivetrain.DifferentialDrivetrain;
import first.robot.operator_interface.OperatorInterface;

public class DifferentialDrivetrainCommandFactory {

  private DifferentialDrivetrainCommandFactory() {}

  public static void registerCommands(
      OperatorInterface oi, DifferentialDrivetrain differentialDrivetrain) {
    /*
     * Set up the default command for the drivetrain. The joysticks' values map to percentage of the
     * maximum velocities. The velocities may be specified from either the robot's frame of
     * reference or the field's frame of reference. In the robot's frame of reference, the positive
     * x direction is forward; the positive y direction, left; position rotation, CCW. In the field
     * frame of reference, the velocities are relative to the driver: the positive x direction is
     * away from the driver's alliance wall, and the positive y direction is to the driver's left
     * (the drivetrain accounts for which alliance the driver is on). This is why the left
     * joystick's y axis specifies the velocity in the x direction and the left joystick's x axis
     * specifies the velocity in the y direction.
     */
    differentialDrivetrain.setDefaultCommand(
        new ArcadeDrive(differentialDrivetrain, oi::getTranslateX, oi::getRotate));
  }
}
