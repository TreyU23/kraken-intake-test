package frc.robot.opmodes;

import static frc.robot.constants.ShooterConstants.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.mechanisms.Shooter;
import frc.robot.mechanisms.Turret;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/**
 * Hands-free sweep through Shooter (hood, flywheel, distance interpolation) and Mirage-style Turret
 * (angle wrapping, nearest-branch, backlash) so you can watch both Mechanism2d views in simulation
 * without a gamepad.
 */
@Autonomous(
    name = "Shooter & Turret Sweep Test",
    description = "Runs Shooter and Turret commands in sequence and parallel")
public class ShooterTurretSweepTest implements OpMode {
  private final Trigger m_enabled = new Trigger(RobotState::isEnabled);

  public ShooterTurretSweepTest(Robot robot) {
    var container = robot.getRobotContainer();
    m_enabled.onTrue(sweep(container.getShooter(), container.getTurret()));
  }

  private static Command sweep(Shooter shooter, Turret turret) {
    return Command.noRequirements(
            coroutine -> {
              // Aim turret + run close shot simultaneously.
              coroutine.awaitAll(
                  turret.setAngleCmd(Degrees.of(90.0)),
                  shooter
                      .shootCmd(kHoodClosePosition, kFlywheelCloseVelocity)
                      .withTimeout(Seconds.of(2.0)));

              // Swing turret across 180 deg while running distance-interpolated scoring shot.
              coroutine.awaitAll(
                  turret.setAngleCmd(Degrees.of(-135.0)),
                  shooter
                      .aimForDistanceCmd(() -> 4.0, () -> false)
                      .withTimeout(Seconds.of(2.0)));

              // Feed shot at -90 deg.
              coroutine.awaitAll(
                  turret.setAngleCmd(Degrees.of(-90.0)),
                  shooter
                      .aimForDistanceCmd(() -> 6.2, () -> true)
                      .withTimeout(Seconds.of(2.0)));

              // Return turret to 0 deg and stow hood.
              coroutine.awaitAll(
                  turret.setAngleCmd(Degrees.of(0.0)),
                  shooter.setHoodPositionCmd(kHoodStowPosition));
            })
        .named("Shooter & Turret Sweep Test");
  }
}
