// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Seconds;
import com.ctre.phoenix6.HootTelemetryBackend;
import com.ctre.phoenix6.SignalLogger;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.TimedRobot;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.telemetry.MultiTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;

@Logged
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  public Robot() {
    m_robotContainer = new RobotContainer();

    TelemetryRegistry.registerBackend(
        "",
        new MultiTelemetryBackend(
            new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), "/Telemetry"),
            new HootTelemetryBackend()));

    Epilogue.configure(
        config -> {
          config.root = "Robot";
          config.minimumImportance = Logged.Importance.DEBUG;
          config.loggingPeriod = Seconds.of(DEFAULT_PERIOD);
          config.loggingPeriodOffset = Seconds.of(DEFAULT_PERIOD / 2.0);
        });
    Epilogue.bind(this);
  }

  public RobotContainer getRobotContainer() {
    return m_robotContainer;
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    m_robotContainer.periodic();
  }

  @Override
  public void disabledInit() {
  }

  @Override
  public void disabledPeriodic() {
  }

  @Override
  public void disabledExit() {
  }

  @Override
  public void autonomousInit() {
    SignalLogger.start();

    if (m_autonomousCommand != null) {
      Scheduler.getDefault().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void autonomousExit() {
    SignalLogger.stop();
  }

  @Override
  public void teleopInit() {
    SignalLogger.start();

    if (m_autonomousCommand != null) {
      Scheduler.getDefault().cancel(m_autonomousCommand);
    }
  }

  @Override
  public void teleopPeriodic() {
  }

  @Override
  public void teleopExit() {
    SignalLogger.stop();
  }

  @Override
  public void utilityInit() {
    Scheduler.getDefault().cancelAll();
  }

  @Override
  public void utilityPeriodic() {
  }

  @Override
  public void utilityExit() {
  }
}
