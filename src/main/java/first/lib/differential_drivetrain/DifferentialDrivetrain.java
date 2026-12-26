// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.lib.differential_drivetrain;

import static first.lib.differential_drivetrain.DifferentialDrivetrainConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.util.DriveFeedforwards;
import first.lib.RobotConfig;
import first.lib.util.DifferentialRobotOdometry;
import first.lib.util.FieldFlipping;
import first.lib.util.LoggedTracer;
import first.lib.util.RobotOdometry;
import first.robot.Field2d;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.DifferentialDriveWheelVelocities;
import org.wpilib.system.Timer;

public class DifferentialDrivetrain extends SubsystemBase {
  private final DifferentialDrivetrainIO io;
  private final DifferentialDrivetrainIOInputsAutoLogged inputs =
      new DifferentialDrivetrainIOInputsAutoLogged();

  private final DifferentialRobotOdometry odometry;

  /** Creates a new Drivetrain. */
  public DifferentialDrivetrain(DifferentialDrivetrainIO io) {
    this.io = io;

    this.odometry = new DifferentialRobotOdometry();
    RobotOdometry.setInstance(this.odometry);

    // flip auto paths about the center of the field, which is the origin from 2027
    FieldFlipping.configurePathLibraries();
    AutoBuilder.configure(
        this::getPose, // Robot pose supplier
        this::resetPose, // Method to reset odometry (will be called if your auto has a starting
        // pose)
        this::getRobotRelativeVelocities, // ChassisVelocities supplier. MUST BE ROBOT RELATIVE
        this::applyRobotVelocities, // Method that will drive the robot given ROBOT RELATIVE
        // ChassisVelocities
        new PPLTVController(0.02),
        RobotConfig.getInstance().getPathPlannerRobotConfig(),
        this::shouldFlipAutoPath,
        this // Reference to this subsystem to set requirements
        );
  }

  public void arcadeDrive(double xVelocityMPS, double rotationalVelocityRPS) {

    io.driveRobotRelative(xVelocityMPS, rotationalVelocityRPS, true);
  }

  /**
   * Returns the pose of the robot (e.g., x and y position of the robot on the field and the robot's
   * rotation). The pose is in WPILib's field coordinate system (from 2027, the origin is the center
   * of the field, and the positive x axis points toward the blue alliance wall). Zero degrees is
   * aligned to the positive x axis and increases in the CCW direction.
   *
   * @return the pose of the robot
   */
  private Pose2d getPose() {
    return this.odometry.getEstimatedPose();
  }

  /**
   * Sets the odometry of the robot to the specified pose. This method should only be invoked when
   * the rotation of the robot is known (e.g., at the start of an autonomous path). The pose is in
   * WPILib's field coordinate system (from 2027, the origin is the center of the field, and the
   * positive x axis points toward the blue alliance wall). Zero degrees is aligned to the positive
   * x axis and increases in the CCW direction.
   *
   * @param pose the specified pose to which is set the odometry
   */
  public void resetPose(Pose2d pose) {
    this.odometry.resetPose(
        Rotation2d.fromDegrees(this.inputs.headingDeg),
        this.inputs.leftPositionMeters,
        this.inputs.rightPositionMeters,
        pose);
  }

  /**
   * Returns the robot-relative velocities of the robot.
   *
   * @return the robot-relative velocities of the robot
   */
  private ChassisVelocities getRobotRelativeVelocities() {

    return RobotConfig.getInstance()
        .getDifferentialDriveKinematics()
        .toChassisVelocities(
            new DifferentialDriveWheelVelocities(
                this.inputs.leftVelocityMPS, this.inputs.rightVelocityMPS));
  }

  /**
   * Applies the specified robot-relative speeds to the drivetrain along with the specified feed
   * forward forces.
   *
   * @param chassisVelocities the robot-relative speeds of the robot
   * @param feedforwards the feed forward forces to apply
   */
  private void applyRobotVelocities(
      ChassisVelocities chassisVelocities, DriveFeedforwards feedforwards) {
    this.io.applyRobotVelocities(
        chassisVelocities,
        feedforwards.robotRelativeForcesX(),
        feedforwards.robotRelativeForcesY(),
        false);
  }

  /**
   * Returns true if the auto path, which is always defined for a blue alliance robot, should be
   * flipped to the red alliance side of the field.
   *
   * @return true if the auto path should be flipped to the red alliance side of the field
   */
  private boolean shouldFlipAutoPath() {
    return Field2d.getInstance().getAlliance() == Alliance.RED;
  }

  @Override
  public void periodic() {
    this.io.updateInputs(this.inputs);
    Logger.processInputs(SUBSYSTEM_NAME, this.inputs);

    // update odometry
    this.odometry.updateWithTime(
        Timer.getTimestamp(), // FIXME: verify this is the correct timestamp (timebase) to use
        Rotation2d.fromDegrees(inputs.headingDeg),
        inputs.leftPositionMeters,
        inputs.rightPositionMeters);

    Pose2d pose = this.odometry.getEstimatedPose();
    Logger.recordOutput(SUBSYSTEM_NAME + "/Pose", pose);

    // Record cycle time
    LoggedTracer.endPart("Drivetrain");
  }
}
