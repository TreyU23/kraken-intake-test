package frc.robot.mechanisms;

import static frc.robot.constants.IntakeConstants.*;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;

/**
 * Physics model for the intake's two Kraken X60s, so the real Intake code (Phoenix closed loop
 * included) runs unchanged in simulation.
 *
 * <p>The pivot is modeled as a uniform arm. Gravity is only simulated when {@link
 * frc.robot.constants.IntakeConstants#kPivotArmAttached} is true, matching whether kG is in use.
 */
final class IntakeSim {
  private final TalonFXSimState m_pivotSim;
  private final TalonFXSimState m_rollerSim;
  private final SingleJointedArmSim m_arm;
  private final DCMotorSim m_roller;

  /** Arm angle (radians) when the encoder was seeded; raw rotor position is relative to this. */
  private final double m_startAngleRad = kPivotStartingAngle.in(Radians);

  IntakeSim(TalonFX pivotMotor, TalonFX rollerMotor) {
    m_pivotSim = pivotMotor.getSimState();
    m_rollerSim = rollerMotor.getSimState();

    // Sim state ignores the user-level Inverted setting but follows Orientation, so match them.
    m_pivotSim.Orientation = orientationFor(kPivotInverted);
    m_rollerSim.Orientation = orientationFor(kRollerInverted);
    double battery = RobotController.getBatteryVoltage();
    m_pivotSim.setSupplyVoltage(battery);
    m_rollerSim.setSupplyVoltage(battery);

    // Phoenix simulates Pro features without a license, so model the FOC curve.
    DCMotor kraken = DCMotor.getKrakenX60Foc(1);

    m_arm =
        new SingleJointedArmSim(
            kraken,
            kPivotGearRatio,
            SingleJointedArmSim.estimateMOI(kSimArmLengthMeters, kSimArmMassKg),
            kSimArmLengthMeters,
            kSimArmMinAngle.in(Radians),
            kSimArmMaxAngle.in(Radians),
            kPivotArmAttached,
            m_startAngleRad);

    m_roller =
        new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(kraken, kSimRollerMoi, kRollerGearRatio),
            kraken);
  }

  /** Feeds motor voltages into the models and writes the resulting rotor states back. */
  void update(double dtSeconds) {
    double battery = RobotController.getBatteryVoltage();
    m_pivotSim.setSupplyVoltage(battery);
    m_rollerSim.setSupplyVoltage(battery);

    m_arm.setInputVoltage(m_pivotSim.getMotorVoltage());
    m_arm.update(dtSeconds);
    m_pivotSim.setRawRotorPosition(
        Radians.of((m_arm.getAngle() - m_startAngleRad) * kPivotGearRatio));
    m_pivotSim.setRotorVelocity(RadiansPerSecond.of(m_arm.getVelocity() * kPivotGearRatio));

    m_roller.setInputVoltage(m_rollerSim.getMotorVoltage());
    m_roller.update(dtSeconds);
    m_rollerSim.setRawRotorPosition(
        Radians.of(m_roller.getAngularPosition() * kRollerGearRatio));
    m_rollerSim.setRotorVelocity(
        RadiansPerSecond.of(m_roller.getAngularVelocity() * kRollerGearRatio));
  }

  private static ChassisReference orientationFor(InvertedValue inverted) {
    return inverted == InvertedValue.Clockwise_Positive
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }
}
