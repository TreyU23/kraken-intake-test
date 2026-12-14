package frc.robot;

import frc.robot.constants.DriverConstants;
import frc.robot.mechanisms.Intake;
import frc.robot.mechanisms.Shooter;
import frc.robot.mechanisms.Turret;
import org.wpilib.command3.button.CommandGamepad;

/**
 * Owns all mechanisms, controllers, default commands, and visualizers, following the Team 1706
 * RobotContainer pattern while keeping OpMode-specific bindings inside each OpMode.
 */
public class RobotContainer {
  private final CommandGamepad m_driverController =
      new CommandGamepad(DriverConstants.kDriverControllerPort);

  private final Intake m_intake = new Intake();
  private final Shooter m_shooter = new Shooter();
  private final Turret m_turret = new Turret();

  private final IntakeVisualizer m_intakeVisualizer = new IntakeVisualizer();
  private final ShooterVisualizer m_shooterVisualizer = new ShooterVisualizer();
  private final TurretVisualizer m_turretVisualizer = new TurretVisualizer();

  public RobotContainer() {
    configureDefaultCommands();
  }

  private void configureDefaultCommands() {
    m_intake.setDefaultCommand(m_intake.idle());
    m_shooter.setDefaultCommand(m_shooter.idle());
    m_turret.setDefaultCommand(m_turret.idle());
  }

  public CommandGamepad getDriverController() {
    return m_driverController;
  }

  public Intake getIntake() {
    return m_intake;
  }

  public Shooter getShooter() {
    return m_shooter;
  }

  public Turret getTurret() {
    return m_turret;
  }

  public void periodic() {
    m_intake.periodic();
    m_shooter.periodic();
    m_turret.periodic();

    m_intakeVisualizer.update(m_intake);
    m_shooterVisualizer.update(m_shooter);
    m_turretVisualizer.update(m_turret);
  }

  public void disabledPeriodic() {
    m_intake.holdCurrentPivotAngle();
    m_shooter.holdCurrentHoodPosition();
    m_turret.holdCurrentAngle();
  }

  public void simulationPeriodic(double dtSeconds) {
    m_intake.updateSim(dtSeconds);
    m_shooter.updateSim(dtSeconds);
    m_turret.updateSim(dtSeconds);
  }
}
