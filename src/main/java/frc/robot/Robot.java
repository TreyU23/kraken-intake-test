package frc.robot;

import frc.robot.constants.DriverConstants;
import frc.robot.mechanisms.Intake;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.telemetry.Telemetry;

/**
 * Intake test robot. OpModes in this package (and below) are found automatically and show up in
 * the Driver Station: "Intake Bench Test" (teleop) and "Intake Sweep Test" (autonomous).
 */
public class Robot extends OpModeRobot {
  public final Intake intake = new Intake();
  public final CommandGamepad driver = new CommandGamepad(DriverConstants.kDriverControllerPort);

  private final IntakeVisualizer m_visualizer = new IntakeVisualizer();

  public Robot() {}

  @Override
  public void robotPeriodic() {
    // Fresh sensor data first, so commands and telemetry see this loop's values.
    intake.refreshSignals();
    Scheduler.getDefault().run();

    intake.logTelemetry();
    m_visualizer.update(intake);
    Telemetry.log("Scheduler", Scheduler.getDefault());
  }

  @Override
  public void disabledPeriodic() {
    intake.holdCurrentPivotAngle();
  }

  @Override
  public void simulationPeriodic() {
    intake.updateSim(DEFAULT_PERIOD);
  }
}
