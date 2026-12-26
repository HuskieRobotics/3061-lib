package first.robot.visualizations;

import first.lib.RobotConfig;
import first.robot.subsystems.elevator.Elevator;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

public class RobotVisualization {

  private LoggedMechanism2d intakeVisualization2D;

  private LoggedMechanismLigament2d ledDisplayBox;
  private final double kLEDHeight = UnitConversions.inchesToMeters(12.75);
  private final double kLEDLength = UnitConversions.inchesToMeters(6.0);

  private LoggedMechanismLigament2d intakeBox;
  private final double kIntakeRootPosX = UnitConversions.inchesToMeters(17.25);
  private final double kIntakeRootPosY = UnitConversions.inchesToMeters(7.00);
  private final double kIntakeDepth = UnitConversions.inchesToMeters(11.0);

  private LoggedMechanism2d climberVisualization2D;

  private Elevator elevator;
  private LoggedMechanismLigament2d climberBox;
  private final double kClimberRootPosY = UnitConversions.inchesToMeters(4.875);
  private final double kClimberRootPosZ = UnitConversions.inchesToMeters(20.25);
  private final double kClimberLength = UnitConversions.inchesToMeters(10.0);

  public RobotVisualization(Elevator elevator) {
    if (RobotBase.isReal()) return;

    this.elevator = elevator;
    init2dVisualization();
  }

  private void init2dVisualization() {
    intakeVisualization2D =
        new LoggedMechanism2d(RobotConfig.getInstance().getRobotLengthWithBumpersMeters(), 3.0);

    // LEDs
    LoggedMechanismRoot2d ledDisplayRoot =
        intakeVisualization2D.getRoot("ledDisplay", 0.0, kLEDHeight); // this goes above the robot
    ledDisplayBox =
        new LoggedMechanismLigament2d(
            "LED State", kLEDLength, 0.0, 1.0, new Color8Bit(Color.BLACK));
    ledDisplayRoot.append(ledDisplayBox);

    // Intake
    // FIXME: update for manipulator or combine with elevator
    LoggedMechanismRoot2d intakeRoot =
        intakeVisualization2D.getRoot("intakeRoot", kIntakeRootPosX, kIntakeRootPosY);
    intakeBox =
        new LoggedMechanismLigament2d(
            "intake", kIntakeDepth, 0.0, 80.0, new Color8Bit(Color.WHITE));
    intakeRoot.append(this.intakeBox);
    climberVisualization2D =
        new LoggedMechanism2d(RobotConfig.getInstance().getRobotLengthWithBumpersMeters(), 3.0);

    // Climber
    // FIXME: update for elevator
    LoggedMechanismRoot2d climberRoot =
        climberVisualization2D.getRoot("climberRoot", kClimberRootPosY, kClimberRootPosZ);
    climberBox =
        new LoggedMechanismLigament2d(
            "climber", kClimberLength, 0.0, 5.0, new Color8Bit(Color.ORANGE));
    climberRoot.append(this.climberBox);
  }

  public void update() {
    if (RobotBase.isReal()) return;

    // climberBox.setAngle(climber.getAngle().in(Degrees));

    // if (intake.isDeployed()) {
    //   intakeBox.setLength(kIntakeDepth * 2.0);
    // } else {
    //   intakeBox.setLength(kIntakeDepth);
    // }

    Logger.recordOutput("Visualization/Intake", this.intakeVisualization2D);
    Logger.recordOutput("Visualization/Climber", this.climberVisualization2D);
  }
}
