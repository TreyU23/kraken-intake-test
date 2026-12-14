package frc.robot.mechanisms;

import static frc.robot.constants.TurretConstants.*;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * Physics model for the Mirage-style turret Kraken X60 and its two CRT CANcoders, so the real
 * Turret code (Phoenix closed loop, soft limits, and CRT signals) runs unchanged in simulation.
 */
final class TurretSim {
  private final TalonFXSimState m_motorSim;
  private final CANcoderSimState m_cancoder10TSim;
  private final CANcoderSimState m_cancoder11TSim;
  private final SingleJointedArmSim m_turret;

  private final double m_startAngleRad = kStartingAngle.in(Radians);

  TurretSim(TalonFX motor, CANcoder cancoder10T, CANcoder cancoder11T) {
    m_motorSim = motor.getSimState();
    m_cancoder10TSim = cancoder10T.getSimState();
    m_cancoder11TSim = cancoder11T.getSimState();

    m_motorSim.Orientation = orientationFor(kMotorInverted);
    m_cancoder10TSim.Orientation = ChassisReference.CounterClockwise_Positive;
    m_cancoder11TSim.Orientation = ChassisReference.Clockwise_Positive;
    double battery = RobotController.getBatteryVoltage();
    m_motorSim.setSupplyVoltage(battery);
    m_cancoder10TSim.setSupplyVoltage(battery);
    m_cancoder11TSim.setSupplyVoltage(battery);

    DCMotor kraken = DCMotor.getKrakenX60Foc(1);

    // Zero-gravity rotational plant with hard stops at the turret's travel bounds.
    m_turret =
        new SingleJointedArmSim(
            kraken,
            kGearRatio,
            kSimMoi,
            kSimBarrelLengthMeters,
            kMinAngle.in(Radians),
            kMaxAngle.in(Radians),
            false,
            m_startAngleRad);

    updateEncoders(m_startAngleRad, 0.0);
  }

  void update(double dtSeconds) {
    double battery = RobotController.getBatteryVoltage();
    m_motorSim.setSupplyVoltage(battery);
    m_cancoder10TSim.setSupplyVoltage(battery);
    m_cancoder11TSim.setSupplyVoltage(battery);

    m_turret.setInputVoltage(m_motorSim.getMotorVoltage());
    m_turret.update(dtSeconds);

    updateEncoders(m_turret.getAngle(), m_turret.getVelocity());
  }

  private void updateEncoders(double angleRad, double velocityRadPerSec) {
    m_motorSim.setRawRotorPosition(Radians.of((angleRad - m_startAngleRad) * kGearRatio));
    m_motorSim.setRotorVelocity(RadiansPerSecond.of(velocityRadPerSec * kGearRatio));

    double angleRot = angleRad / (2.0 * Math.PI);
    double velocityRps = velocityRadPerSec / (2.0 * Math.PI);

    m_cancoder10TSim.setRawPosition(angleRot * k10TEncoderRatio);
    m_cancoder10TSim.setVelocity(velocityRps * k10TEncoderRatio);

    m_cancoder11TSim.setRawPosition(angleRot * k11TEncoderRatio);
    m_cancoder11TSim.setVelocity(velocityRps * k11TEncoderRatio);
  }

  private static ChassisReference orientationFor(InvertedValue inverted) {
    return inverted == InvertedValue.Clockwise_Positive
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }
}
