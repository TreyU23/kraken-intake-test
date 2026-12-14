package frc.robot.opmodes;

import static frc.robot.constants.ShooterConstants.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;

import frc.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

/**
 * Gamepad-driven bench/sim test of the Shooter and Mirage-style Turret commands.
 *
 * <table>
 *   <caption>Bindings</caption>
 *   <tr><td>A (face down, hold)</td><td>shootCmd: close shot</td></tr>
 *   <tr><td>B (face right, hold)</td><td>shootCmd: mid shot</td></tr>
 *   <tr><td>Y (face up, hold)</td><td>shootCmd: far shot</td></tr>
 *   <tr><td>X (face left, hold)</td><td>shootCmd: feed shot</td></tr>
 *   <tr><td>Right bumper (hold)</td><td>setVelocityCmd: mid flywheel speed only</td></tr>
 *   <tr><td>Left bumper (press)</td><td>setHoodPositionCmd: stow hood (0 rot)</td></tr>
 *   <tr><td>D-pad Up/Right/Down/Left</td><td>turret setAngleCmd: 0 / -90 / 180 / +90 deg</td></tr>
 *   <tr><td>Right trigger (hold)</td><td>turret trackAngleCmd: analog sweep via left stick X</td></tr>
 * </table>
 */
@Teleop(
    name = "Shooter & Turret Bench Test",
    description = "Gamepad test of Shooter and Mirage-style Turret commands")
public class ShooterTurretBenchTest implements OpMode {
  public ShooterTurretBenchTest(Robot robot) {
    var container = robot.getRobotContainer();
    var shooter = container.getShooter();
    var turret = container.getTurret();
    var pad = container.getDriverController();

    pad.faceDown().whileTrue(shooter.shootCmd(kHoodClosePosition, kFlywheelCloseVelocity));
    pad.faceRight().whileTrue(shooter.shootCmd(kHoodMidPosition, kFlywheelMidVelocity));
    pad.faceUp().whileTrue(shooter.shootCmd(kHoodFarPosition, kFlywheelFarVelocity));
    pad.faceLeft().whileTrue(shooter.shootCmd(kHoodFeedPosition, kFlywheelFeedVelocity));

    pad.rightBumper().whileTrue(shooter.setVelocityCmd(kFlywheelMidVelocity));
    pad.leftBumper().onTrue(shooter.setHoodPositionCmd(kHoodStowPosition));

    pad.dpadUp().onTrue(turret.setAngleCmd(Degrees.of(0.0)));
    pad.dpadRight().onTrue(turret.setAngleCmd(Degrees.of(-90.0)));
    pad.dpadDown().onTrue(turret.setAngleCmd(Degrees.of(180.0)));
    pad.dpadLeft().onTrue(turret.setAngleCmd(Degrees.of(90.0)));

    pad.rightTrigger().whileTrue(turret.trackAngleCmd(() -> Rotations.of(-pad.getLeftX() * 0.5)));
  }
}
