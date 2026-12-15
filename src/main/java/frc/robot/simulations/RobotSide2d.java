package frc.robot.simulations;

import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.Logged.Strategy;
import org.wpilib.math.util.Units;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;

@Logged(strategy = Strategy.OPT_IN)
public class RobotSide2d {
    private static double RobotFrameLength = Units.inchesToMeters(24);
    private static double RobotFrameHeight = Units.inchesToMeters(2);

    private static double DisplayLenght = Units.inchesToMeters(50);
    private static double DisplayHeight = Units.inchesToMeters(2);

    private static double FrameOffsetLength = (DisplayLenght-RobotFrameLength)/2;
    private static double FrameOffsetHeight = Units.inchesToMeters(2);

    private static double ArmLength = Units.inchesToMeters(10);

    private double m_setAngle = 0.0;

    @Logged(name = "RobotSide2d")
    private final Mechanism2d m_mech2d = new Mechanism2d(DisplayLenght, DisplayHeight);
    // Create Robot Frame root point 8in form the left side and 2in off the ground.
    private final MechanismRoot2d mFrame2dRoot = m_mech2d.getRoot("Frame Root", FrameOffsetLength, FrameOffsetHeight);
    // Create Robot Frame with lenght of the robot.
    private final MechanismLigament2d m_frame = mFrame2dRoot.append(new MechanismLigament2d("Frame", RobotFrameLength, 0, 48, new Color8Bit(Color.BLUE)));

    // Create Arm root point.

    @Logged(name = "Arm Simulation")
    private final MechanismRoot2d m_Arm2dRoot = m_mech2d.getRoot("Arm Root Upper", (RobotFrameLength - Units.inchesToMeters(4)), (FrameOffsetHeight+RobotFrameHeight +Units.inchesToMeters(2)));
    private final MechanismLigament2d m_arm2d = m_Arm2dRoot.append(new MechanismLigament2d("Arm Upper", ArmLength, m_setAngle, 6.0, new Color8Bit(Color.ALICE_BLUE)));

    public void ArmAngle(double setAngle) {
        m_setAngle = setAngle;
        // Intake positions are already in degrees (0 = flat, 90 = straight up), same as setAngle().
        m_arm2d.setAngle(m_setAngle);
    }
}
