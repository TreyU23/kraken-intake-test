package frc.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.telemetry.Telemetry;

/**
 * Commands v3 test robot for Intake, Shooter, and Mirage-style Turret. OpModes in this package
 * (and below) are discovered automatically and appear in the Driver Station.
 */
public class Robot extends OpModeRobot {
  private final RobotContainer m_robotContainer = new RobotContainer();

  public Robot() {}

  public RobotContainer getRobotContainer() {
    return m_robotContainer;
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    m_robotContainer.periodic();
    Telemetry.log("Scheduler", Scheduler.getDefault());
  }

  @Override
  public void disabledPeriodic() {
    m_robotContainer.disabledPeriodic();
  }

  @Override
  public void simulationPeriodic() {
    m_robotContainer.simulationPeriodic(DEFAULT_PERIOD);
  }
}
