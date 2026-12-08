# Intake Test (Kraken X60, Commands v3)

A test project for a two-motor intake: a **pivot** (closed-loop position) and a **roller**
(open-loop voltage), each on a Kraken X60. It runs on real Krakens on a bench, in simulation, and
in CI, and it publishes everything so you can watch it.

| | Version |
|---|---|
| WPILib / GradleRIO | `2027.0.0-alpha-8` |
| Commands | v3 (`org.wpilib.command3`) |
| Phoenix 6 | `26.70.0-alpha-2` |
| Kraken firmware | `26.70.x` |
| Java | 25 |

These are alpha releases, so APIs can change between versions. Don't mix in vendordeps from other
alphas.

## The commands

| Command | What it does | Ends |
|---|---|---|
| `setPositionCmd(Angle)` | Moves the pivot to an angle (clamped to the soft limits) | When the pivot is within 2 deg, or after 1.5 s with a Driver Station alert. The Talon keeps holding afterward. |
| `setVoltageCmd(Voltage)` | Runs the roller at a voltage | When canceled; the roller stops |
| `setPositionAndVoltageCmd(Angle, Voltage)` | Both at once | When canceled; the roller stops, the pivot keeps holding |

The default command (`Intake.Idle`) stops the roller and leaves the pivot holding.

## Hardware setup

1. Wire two Kraken X60s to Systemcore CAN port **S0** (change `kCANBus` in
   `IntakeConstants` for another port or a CANivore).
2. In Phoenix Tuner X **Preview**, set the CAN IDs to **20 (pivot)** and **21 (roller)** and
   update both to firmware **26.70.x**. Older firmware won't talk to this Phoenix version.
3. Clamp the motors down. On a bare bench, the pivot "angle" is the rotor position divided by
   the 25:1 ratio, so 90 deg of pivot is about 6 rotor turns.

### Bench vs. real intake

`kPivotArmAttached` in `IntakeConstants` is **false** by default for bare motors. When the pivot
drives a real arm:

- Set it to `true`. That turns on the gravity feedforward (`kG`) and turns on gravity in the sim.
- Set `kPivotGearRatio`, the soft limits, and `kPivotStartingAngle` to match the arm. The
  encoder is set to `kPivotStartingAngle` at boot, so the arm has to be resting there when
  the robot powers on.
- Re-tune `kG` and the gains. The defaults come from a model of a 3 kg, 0.35 m arm.

Leaving `kG` on with no arm attached pushes the pivot about 2 deg off target, which is outside the
tolerance, so `setPositionCmd` would time out every time.

## Running it

### Simulation

```
./gradlew simulateJava
```

In the sim GUI's Driver Station panel, pick **Autonomous** with **Intake Sweep Test** (runs every
command hands-free) or **Teleop** with **Intake Bench Test** (gamepad), then enable.

### On the robot

Deploy with **WPILib: Deploy Robot Code**, then in the 2027 Driver Station pick an OpMode and
enable.

**Intake Bench Test** (teleop), gamepad on port 1:

| Button | Command |
|---|---|
| A (face down) | `setPositionCmd` deploy (0 deg) |
| B (face right) | `setPositionCmd` mid (45 deg) |
| Y (face up) | `setPositionCmd` stow (90 deg) |
| Right bumper (hold) | `setVoltageCmd` intake (8 V) |
| Left bumper (hold) | `setVoltageCmd` eject (-6 V) |
| Right trigger (hold) | `setPositionAndVoltageCmd` deploy + intake |

**Intake Sweep Test** (autonomous): deploy → intake 1.5 s → eject 0.75 s → stow → mid + intake
for 2 s → stow.

While disabled, the pivot setpoint keeps tracking the current angle, so enabling never snaps
the pivot back to an old target after it's been moved by hand.

## Viewing it

Everything is under `/Telemetry` in NetworkTables, so it works in the sim GUI, AdvantageScope,
and Elastic.

| Path | What |
|---|---|
| `/Telemetry/IntakeMechanism` | Mechanism2d: orange arm (measured), gray line (setpoint), cyan spoke (roller spin) |
| `/Telemetry/Intake/Pivot/*` | Angle, target, at-target, velocity, applied volts, stator amps |
| `/Telemetry/Intake/Roller/*` | Velocity (roller rps), applied volts, stator amps |
| `/Telemetry/Intake/ActiveCommand` | Name of the command that owns the intake |
| `/Telemetry/Scheduler` | Commands v3 scheduler snapshot (every running command, including nested ones) |

## Tests

```
./gradlew test
```

`IntakeSimTest` runs the real commands through the v3 scheduler against Phoenix-simulated Krakens.
It checks that `setPositionCmd` reaches its target and finishes, that out-of-range targets are
clamped, that `setVoltageCmd` spins the roller until canceled and then stops it, and that the
combined command does both. GitHub Actions runs `./gradlew build` (compile + tests) on every push.

## Layout

```
src/main/java/frc/robot/
  Main.java, Robot.java          OpModeRobot; refresh signals -> scheduler -> telemetry
  IntakeVisualizer.java          Mechanism2d
  constants/IntakeConstants.java CAN, gains, limits, bench switch, sim model
  mechanisms/Intake.java         The mechanism and its commands
  mechanisms/IntakeSim.java      Kraken X60 physics for simulation
  opmodes/IntakeBenchTest.java   Teleop: gamepad bindings
  opmodes/IntakeSweepTest.java   Autonomous: hands-free sequence
src/test/java/.../IntakeSimTest.java
```
