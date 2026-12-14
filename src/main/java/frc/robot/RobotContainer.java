package frc.robot;

import frc.robot.constants.IntakeConstants.Arm;
import frc.robot.constants.IntakeConstants.Roller;
import frc.robot.mechanisms.Intake;
import frc.robot.mechanisms.Shooter;
import frc.robot.mechanisms.Turret;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.epilogue.Logged;

@Logged()
public class RobotContainer {
  private final CommandXboxController m_driverController = new CommandXboxController(0);

  private final Intake m_intake = new Intake();
  private final Shooter m_shooter = new Shooter();
  private final Turret m_turret = new Turret(() -> 1.0);

  public RobotContainer() {
    configureDefaultCommands();
    configureButtonBindings();
  }

  private void configureDefaultCommands() {
  }

  private void configureButtonBindings() {
    m_driverController.leftBumper().whileTrue(m_intake.setIntakeCmd(Arm.kIntakePosition, Roller.kIntakeVoltage));

    m_driverController.rightTrigger().whileTrue(m_shooter.setShooterCmd(1.0, 30.0));

    m_driverController.dpadUp().onTrue(m_shooter.shooterAdjustCmd(0.15, 10.0));
    m_driverController.dpadDown().onTrue(m_shooter.shooterAdjustCmd(-0.15, -10.0));

    m_driverController.dpadLeft().onTrue(m_turret.turretAdjustCmd(-0.15));
    m_driverController.dpadRight().onTrue(m_turret.turretAdjustCmd(0.15));
  }

  public void periodic() {
    m_turret.periodic();
  }
}
