# 1771 Robot Template

[![CI](../../actions/workflows/ci.yml/badge.svg)](../../actions/workflows/ci.yml)

The starting point for Team 1771's robot code: a swerve drive, an example mechanism, logging, simulation and replay.

It uses Java 25, WPILib 2027 with Commands v3, [AdvantageKit](https://docs.advantagekit.org) and [CTRE Phoenix 6](https://v6.docs.ctr-electronics.com).

- [CONTRIBUTING.md](CONTRIBUTING.md): how to make a change
- [docs/STYLE.md](docs/STYLE.md): naming, units and code conventions

## Setup

1. Install [WPILib 2027](https://docs.wpilib.org), which includes Java and VS Code.
2. Clone this repo and open the folder in your editor. We recommend [IntelliJ IDEA](https://www.jetbrains.com/idea/), but the VS Code that comes with WPILib works too.
   - In IntelliJ, set **Settings > Build, Execution, Deployment > Build Tools > Gradle > Gradle JVM** to Java 25. The WPILib install has one in its `jdk` folder.
3. Check that it builds:

```sh
./gradlew build
```

On Windows, use `gradlew.bat` instead of `./gradlew`.

## Starting a new robot

Values that depend on the robot are set to 0. **Simulation crashes with `gearing must be greater than zero` until the swerve gear ratios are filled in.** Nothing warns you about the other values, so go through the whole list.

In [`SwerveConstants.java`](src/main/java/frc/robot/mechanisms/swerve/SwerveConstants.java):

- [ ] Max linear speed, wheel base and track width
- [ ] Slip current, and the drive and steer current limits (at 0 A, the motors can't move)
- [ ] Motor and encoder directions
- [ ] Pigeon ID and mount pose (this overwrites any calibration saved on the Pigeon)
- [ ] Drive, steer and coupling gear ratios
- [ ] Wheel radius, in meters
- [ ] Drive and steer gains, in volts per motor rotation/s for drive and volts per module rotation for steer kP
- [ ] Drive ramp periods, if you want any
- [ ] Motor types
- [ ] Each module's steer, drive and CANcoder IDs, and its magnet offset

Elsewhere:

- [ ] The title and first paragraph of this README
- [ ] CAN bus names in [`Constants.java`](src/main/java/frc/robot/constants/Constants.java)
- [ ] Remove `examplearm` once you have a real mechanism to copy from. Until then it runs like a real one: when enabled in `REAL` mode, it zeroes by driving the TalonFX with ID 20 on `CAN_S2`

## Running

Set `ROBOT_MODE` in [`Constants.java`](src/main/java/frc/robot/constants/Constants.java) first:

| Mode | Use it for | Command |
|---|---|---|
| `SIM` | Simulation on your computer | `./gradlew run` |
| `REAL` | The robot; deploying is blocked in every other mode | `./gradlew deploy` |
| `REPLAY` | Rerunning a log from the robot through the current code | `./gradlew run` |
| `DISABLED` | Running with no hardware or simulated hardware | `./gradlew run` |

On the robot, logs are written to `/U/logs`, so plug in a USB drive. In simulation they go to `logs/`. Open them with AdvantageScope.

**At events,** deploy from a branch whose name starts with `event`. Each deploy then commits everything in the project folder first, so there is a record of the code that ran.

## Layout

| Path | Contents |
|---|---|
| `src/main/java/frc/lib` | Reusable code that works on any robot; never imports from `frc.robot` |
| `src/main/java/frc/robot` | This robot's code |
| `src/main/java/frc/robot/constants` | Constants shared by the whole robot |
| `src/main/java/frc/robot/mechanisms` | One package per mechanism |
| `src/main/deploy` | Files copied to the robot |
| `vendordeps` | Vendor library versions |

### How a mechanism is built

Each mechanism separates its logic from its hardware, so the same logic runs on the robot, in simulation and in replay. [`examplearm`](src/main/java/frc/robot/mechanisms/examplearm) is a small one to copy:

| File | Job |
|---|---|
| `ExampleArm` | The logic: reads inputs, decides what to do, calls the IO |
| `ExampleArmConstants` | IDs, gains, limits and states |
| `ExampleArmIO` | The inputs to log and the actions the hardware can take |
| `ExampleArmIOReal` | Talks to the real motors and sensors |
| `ExampleArmIOSim` | Adds a physics simulation to the real IO |

`ExampleArmIOBlank`, which does nothing, is generated for `REPLAY` and `DISABLED`.

Every loop, `Robot` refreshes sensor signals, updates mechanism inputs, runs commands, runs services, then sends mechanism outputs.
