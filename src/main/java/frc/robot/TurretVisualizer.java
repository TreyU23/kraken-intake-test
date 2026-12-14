package frc.robot;

import static frc.robot.constants.TurretConstants.kMaxAngle;
import static frc.robot.constants.TurretConstants.kMinAngle;
import static frc.robot.constants.TurretConstants.kSimBarrelLengthMeters;
import static org.wpilib.units.Units.Degrees;

import frc.robot.mechanisms.Turret;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * Top-down Mechanism2d view of the turret: 0 deg points straight up (robot forward), with a gray
 * ghost barrel at the setpoint, an orange/green barrel at the measured angle, and dark-gray limit
 * markers.
 *
 * <p>Published at /Telemetry/TurretMechanism. Open it in the sim GUI, AdvantageScope, or Elastic.
 */
final class TurretVisualizer {
  private static final double kForwardOffsetDeg = 90.0;

  private static final Color8Bit kMovingColor = new Color8Bit(Color.ORANGE);
  private static final Color8Bit kAtTargetColor = new Color8Bit(46, 204, 113);

  private final Mechanism2d m_mech = new Mechanism2d(0.8, 0.8);
  private final MechanismLigament2d m_barrel;
  private final MechanismLigament2d m_targetBarrel;

  TurretVisualizer() {
    MechanismRoot2d center = m_mech.getRoot("TurretCenter", 0.4, 0.4);

    // Reference heading (robot forward = straight up).
    center.append(
        new MechanismLigament2d(
            "ForwardRef", 0.12, kForwardOffsetDeg, 2, new Color8Bit(Color.DARK_GRAY)));

    // Soft-limit direction markers.
    center.append(
        new MechanismLigament2d(
            "MinLimit",
            0.16,
            kForwardOffsetDeg + kMinAngle.in(Degrees),
            2,
            new Color8Bit(Color.DARK_GRAY)));
    center.append(
        new MechanismLigament2d(
            "MaxLimit",
            0.16,
            kForwardOffsetDeg + kMaxAngle.in(Degrees),
            2,
            new Color8Bit(Color.DARK_GRAY)));

    m_targetBarrel =
        center.append(
            new MechanismLigament2d(
                "Target",
                kSimBarrelLengthMeters,
                kForwardOffsetDeg,
                2,
                new Color8Bit(Color.LIGHT_GRAY)));
    m_barrel =
        center.append(
            new MechanismLigament2d(
                "Barrel", kSimBarrelLengthMeters, kForwardOffsetDeg, 8, kMovingColor));
  }

  void update(Turret turret) {
    m_barrel.setAngle(kForwardOffsetDeg + turret.getAngle().in(Degrees));
    m_targetBarrel.setAngle(kForwardOffsetDeg + turret.getTargetAngle().in(Degrees));
    m_barrel.setColor(turret.atTarget() ? kAtTargetColor : kMovingColor);

    Telemetry.log("TurretMechanism", m_mech);
  }
}
