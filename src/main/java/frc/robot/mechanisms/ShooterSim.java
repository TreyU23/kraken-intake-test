package frc.robot.mechanisms;

import static frc.robot.constants.ShooterConstants.*;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * Physics model for the shooter's hood and flywheel Kraken X60s, so the real Shooter code (Phoenix
 * closed-loop position and velocity control included) runs unchanged in simulation.
 */
final class ShooterSim {
  private final TalonFXSimState m_hoodSim;
  private final TalonFXSimState m_flywheelSim;
  private final SingleJointedArmSim m_hood;
  private final FlywheelSim m_flywheel;

  private final double m_hoodStartRad = kHoodStartingPosition.in(Radians);
  private double m_flywheelPositionRad = 0.0;

  ShooterSim(TalonFX hoodMotor, TalonFX flywheelMotor) {
    m_hoodSim = hoodMotor.getSimState();
    m_flywheelSim = flywheelMotor.getSimState();

    m_hoodSim.Orientation = orientationFor(kHoodInverted);
    m_flywheelSim.Orientation = orientationFor(kFlywheelInverted);
    double battery = RobotController.getBatteryVoltage();
    m_hoodSim.setSupplyVoltage(battery);
    m_flywheelSim.setSupplyVoltage(battery);

    DCMotor kraken = DCMotor.getKrakenX60Foc(1);

    // Model the hood with hard stops matching the soft-limit range and no gravity (lead-screw /
    // geared sector hood).
    m_hood =
        new SingleJointedArmSim(
            kraken,
            kHoodGearRatio,
            kSimHoodMoi,
            kSimHoodLengthMeters,
            kHoodMinPosition.in(Radians),
            kHoodMaxPosition.in(Radians),
            false,
            m_hoodStartRad);

    m_flywheel =
        new FlywheelSim(
            Models.flywheelFromPhysicalConstants(kraken, kSimFlywheelMoi, kFlywheelGearRatio),
            kraken);
  }

  void update(double dtSeconds) {
    double battery = RobotController.getBatteryVoltage();
    m_hoodSim.setSupplyVoltage(battery);
    m_flywheelSim.setSupplyVoltage(battery);

    m_hood.setInputVoltage(m_hoodSim.getMotorVoltage());
    m_hood.update(dtSeconds);
    m_hoodSim.setRawRotorPosition(
        Radians.of((m_hood.getAngle() - m_hoodStartRad) * kHoodGearRatio));
    m_hoodSim.setRotorVelocity(RadiansPerSecond.of(m_hood.getVelocity() * kHoodGearRatio));

    m_flywheel.setInputVoltage(m_flywheelSim.getMotorVoltage());
    m_flywheel.update(dtSeconds);
    double flywheelVelRadPerSec = m_flywheel.getAngularVelocity();
    m_flywheelPositionRad += flywheelVelRadPerSec * dtSeconds;
    m_flywheelSim.setRawRotorPosition(Radians.of(m_flywheelPositionRad * kFlywheelGearRatio));
    m_flywheelSim.setRotorVelocity(
        RadiansPerSecond.of(flywheelVelRadPerSec * kFlywheelGearRatio));
  }

  private static ChassisReference orientationFor(InvertedValue inverted) {
    return inverted == InvertedValue.Clockwise_Positive
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }
}
