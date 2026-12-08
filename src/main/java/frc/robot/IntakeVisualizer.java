package frc.robot;

import static frc.robot.constants.IntakeConstants.kSimArmLengthMeters;
import static org.wpilib.units.Units.Degrees;

import frc.robot.mechanisms.Intake;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

/**
 * Draws the intake as a Mechanism2d: the arm at its measured angle, a thin ghost arm at the
 * current setpoint, and a spoke on the roller that spins with the real roller position.
 *
 * <p>Published at /Telemetry/IntakeMechanism. Open it in the sim GUI, AdvantageScope, or Elastic.
 */
final class IntakeVisualizer {
  private static final double kRollerRadius = 0.05;

  private final Mechanism2d m_mech = new Mechanism2d(0.8, 0.6);
  private final MechanismLigament2d m_arm;
  private final MechanismLigament2d m_target;
  private final MechanismLigament2d m_rollerSpoke;

  IntakeVisualizer() {
    MechanismRoot2d pivot = m_mech.getRoot("Pivot", 0.2, 0.15);

    m_target =
        pivot.append(
            new MechanismLigament2d(
                "Target", kSimArmLengthMeters, 90, 2, new Color8Bit(Color.LIGHT_GRAY)));
    m_arm =
        pivot.append(
            new MechanismLigament2d(
                "Arm", kSimArmLengthMeters, 90, 8, new Color8Bit(Color.ORANGE)));
    m_rollerSpoke =
        m_arm.append(
            new MechanismLigament2d("Roller", kRollerRadius, 0, 6, new Color8Bit(Color.CYAN)));

    // A short fixed bar so "horizontal" is obvious.
    m_mech
        .getRoot("Floor", 0.0, 0.15)
        .append(new MechanismLigament2d("Floor", 0.8, 0, 2, new Color8Bit(Color.DARK_GRAY)));
  }

  void update(Intake intake) {
    m_arm.setAngle(intake.getPivotAngle().in(Degrees));
    m_target.setAngle(intake.getPivotTarget().in(Degrees));

    // Spoke angle is relative to the arm, so this shows roller spin on its own.
    m_rollerSpoke.setAngle(intake.getRollerPositionRotations() * 360.0);

    Telemetry.log("IntakeMechanism", m_mech);
  }
}
