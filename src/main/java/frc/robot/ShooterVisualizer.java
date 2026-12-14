package frc.robot;

import static frc.robot.constants.ShooterConstants.kHoodMaxPosition;
import static frc.robot.constants.ShooterConstants.kSimHoodLengthMeters;
import static org.wpilib.units.Units.Rotations;

import frc.robot.mechanisms.Shooter;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * Draws the shooter as a Mechanism2d: a spinning flywheel spoke (turns green when at speed), the
 * adjustable hood at its measured angle, and a thin gray ghost line at the hood setpoint.
 *
 * <p>Published at /Telemetry/ShooterMechanism. Open it in the sim GUI, AdvantageScope, or Elastic.
 */
final class ShooterVisualizer {
  private static final double kWheelRadius = 0.08;
  private static final double kHoodMinVisualDeg = 25.0;
  private static final double kHoodMaxVisualDeg = 75.0;

  private static final Color8Bit kIdleWheelColor = new Color8Bit(Color.CYAN);
  private static final Color8Bit kReadyWheelColor = new Color8Bit(46, 204, 113);

  private final Mechanism2d m_mech = new Mechanism2d(0.8, 0.6);
  private final MechanismLigament2d m_hood;
  private final MechanismLigament2d m_hoodTarget;
  private final MechanismLigament2d m_wheelSpoke;

  ShooterVisualizer() {
    MechanismRoot2d wheelCenter = m_mech.getRoot("Flywheel", 0.3, 0.25);
    m_wheelSpoke =
        wheelCenter.append(new MechanismLigament2d("WheelSpoke", kWheelRadius, 0, 6, kIdleWheelColor));

    MechanismRoot2d hoodPivot = m_mech.getRoot("HoodPivot", 0.3, 0.25);
    m_hoodTarget =
        hoodPivot.append(
            new MechanismLigament2d(
                "HoodTarget",
                kSimHoodLengthMeters,
                kHoodMinVisualDeg,
                2,
                new Color8Bit(Color.LIGHT_GRAY)));
    m_hood =
        hoodPivot.append(
            new MechanismLigament2d(
                "Hood",
                kSimHoodLengthMeters,
                kHoodMinVisualDeg,
                8,
                new Color8Bit(Color.ORANGE)));

    m_mech
        .getRoot("Base", 0.1, 0.12)
        .append(new MechanismLigament2d("Base", 0.6, 0, 3, new Color8Bit(Color.DARK_GRAY)));
  }

  void update(Shooter shooter) {
    m_hood.setAngle(hoodRotationsToVisualDeg(shooter.getHoodPosition().in(Rotations)));
    m_hoodTarget.setAngle(hoodRotationsToVisualDeg(shooter.getHoodTarget().in(Rotations)));

    m_wheelSpoke.setAngle(shooter.getFlywheelPositionRotations() * 360.0);
    m_wheelSpoke.setColor(shooter.isFlywheelAtTarget() ? kReadyWheelColor : kIdleWheelColor);

    Telemetry.log("ShooterMechanism", m_mech);
  }

  private static double hoodRotationsToVisualDeg(double rotations) {
    double maxRot = kHoodMaxPosition.in(Rotations);
    double frac = Math.max(0.0, Math.min(1.0, rotations / maxRot));
    return kHoodMinVisualDeg + frac * (kHoodMaxVisualDeg - kHoodMinVisualDeg);
  }
}
