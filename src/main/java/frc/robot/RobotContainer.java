package frc.robot;

import frc.robot.constants.IntakeConstants.Arm;
import frc.robot.constants.IntakeConstants.Roller;
import frc.robot.mechanisms.Intake;
import frc.robot.simulations.RobotSide2d;
import org.wpilib.command3.button.CommandGenericHID;
import org.wpilib.epilogue.Logged;

@Logged()
public class RobotContainer {
  private final CommandGenericHID m_keyboard = new CommandGenericHID(1);

  private final Intake m_intake = new Intake();
  private final RobotSide2d m_simulation = new RobotSide2d();

  public RobotContainer() {
    configureDefaultCommands();
    configureButtonBindings();
  }

  private void configureDefaultCommands() {
  }

  private void configureButtonBindings() {
    m_keyboard.button(0).whileTrue(m_intake.setIntakeCmd(Arm.kIntakePosition, Roller.kIntakeVoltage));
    
    // m_driverController.rightTrigger().whileTrue(m_shooter.setShooterCmd(1.0, 30.0));

    // m_driverController.dpadUp().onTrue(m_shooter.shooterAdjustCmd(0.15, 10.0));
    // m_driverController.dpadDown().onTrue(m_shooter.shooterAdjustCmd(-0.15, -10.0));

    // m_driverController.dpadLeft().onTrue(m_turret.turretAdjustCmd(-0.15));
    // m_driverController.dpadRight().onTrue(m_turret.turretAdjustCmd(0.15));
  }

  public void periodic() {
    m_simulation.ArmAngle(m_intake.getSetPosition());
  }
}
