package frc.robot.mechanisms;

import static frc.robot.constants.ShooterConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.parallel.ResourceAccessMode;
import org.junit.jupiter.api.parallel.ResourceLock;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

/**
 * Runs Shooter commands through the Commands v3 scheduler against Phoenix 6 simulated Kraken X60s.
 */
@ResourceLock(value = "SimState", mode = ResourceAccessMode.READ_WRITE)
class ShooterSimTest {
  private static final double kLoopSeconds = 0.02;
  private static final double kHoodTolRot = kHoodTolerance.in(Rotations);
  private static final double kFlywheelTolRps = kFlywheelTolerance.in(RotationsPerSecond);

  private static Shooter s_shooter;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(), "HAL failed to initialize");
    s_shooter = new Shooter();
    s_shooter.setDefaultCommand(s_shooter.idle());

    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    loopFor(0.25);
  }

  @AfterEach
  void resetShooter() {
    scheduler().cancelAll();
    s_shooter.allowHighHood(true);
    loopFor(0.1);
  }

  @Test
  void setHoodPositionCmdReachesTargetAndClamps() {
    Command moveMid = s_shooter.setHoodPositionCmd(kHoodMidPosition);
    scheduler().schedule(moveMid);
    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(moveMid), 3.0),
        "setHoodPositionCmd never finished; hood at " + hoodRot());
    assertEquals(kHoodMidPosition.in(Rotations), hoodRot(), kHoodTolRot);

    // Out-of-range target clamps to kHoodMaxPosition.
    Command moveTooHigh = s_shooter.setHoodPositionCmd(Rotations.of(10.0));
    scheduler().schedule(moveTooHigh);
    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(moveTooHigh), 3.0),
        "clamped setHoodPositionCmd never finished; hood at " + hoodRot());
    assertEquals(kHoodMaxPosition.in(Rotations), hoodRot(), kHoodTolRot);
  }

  @Test
  void allowHighHoodFalseForcesHoodToStow() {
    s_shooter.allowHighHood(false);
    Command moveMid = s_shooter.setHoodPositionCmd(kHoodMidPosition);
    scheduler().schedule(moveMid);
    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(moveMid), 3.0),
        "interlocked hood command never finished; hood at " + hoodRot());
    assertEquals(kHoodStowPosition.in(Rotations), hoodRot(), kHoodTolRot);
    assertFalse(s_shooter.isHighHoodAllowed());
  }

  @Test
  void spinUpAndWaitCmdReachesTargetVelocity() {
    Command spinUp = s_shooter.spinUpAndWaitCmd(kFlywheelMidVelocity);
    scheduler().schedule(spinUp);
    assertTrue(
        loopUntil(() -> !scheduler().isScheduledOrRunning(spinUp), 3.5),
        "spinUpAndWaitCmd never reached speed; vel=" + flywheelRps());
    assertEquals(kFlywheelMidVelocity.in(RotationsPerSecond), flywheelRps(), kFlywheelTolRps);
  }

  @Test
  void shootCmdRunsBothAndStowsOnCancel() {
    Command shoot = s_shooter.shootCmd(kHoodFarPosition, kFlywheelFarVelocity);
    scheduler().schedule(shoot);
    loopFor(1.8);

    assertTrue(scheduler().isRunning(shoot), "shootCmd should run until canceled");
    assertEquals(kHoodFarPosition.in(Rotations), hoodRot(), kHoodTolRot);
    assertEquals(kFlywheelFarVelocity.in(RotationsPerSecond), flywheelRps(), kFlywheelTolRps);
    assertTrue(s_shooter.isReadyToShoot());

    scheduler().cancel(shoot);
    loopFor(1.0);
    assertEquals(kHoodStowPosition.in(Rotations), hoodRot(), kHoodTolRot, "hood should stow");
    assertEquals(0.0, s_shooter.getFlywheelTarget().in(RotationsPerSecond), 1e-6);
  }

  private static Scheduler scheduler() {
    return Scheduler.getDefault();
  }

  private static double hoodRot() {
    return s_shooter.getHoodPosition().in(Rotations);
  }

  private static double flywheelRps() {
    return s_shooter.getFlywheelVelocity().in(RotationsPerSecond);
  }

  private static void loopOnce() {
    scheduler().run();
    s_shooter.periodic();
    s_shooter.updateSim(kLoopSeconds);
    Timer.delay(kLoopSeconds);
  }

  private static void loopFor(double seconds) {
    for (int i = 0; i < (int) Math.ceil(seconds / kLoopSeconds); i++) {
      loopOnce();
    }
  }

  private static boolean loopUntil(BooleanSupplier done, double timeoutSeconds) {
    for (int i = 0; i < (int) Math.ceil(timeoutSeconds / kLoopSeconds); i++) {
      loopOnce();
      if (done.getAsBoolean()) {
        return true;
      }
    }
    return false;
  }
}
