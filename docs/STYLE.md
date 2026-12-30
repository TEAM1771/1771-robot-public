# Style guide

`./gradlew spotlessApply` handles formatting (google-java-format, AOSP style). This guide covers what it can't.

## Names

| Kind | Style | Example |
|---|---|---|
| Classes, records, enums | `PascalCase` | `SwerveState` |
| Methods, variables | `camelCase` | `getPose` |
| Constants, enum values | `UPPER_SNAKE_CASE` | `GEAR_RATIO` |
| Classes of static helpers | Plural `Utils` | `FieldUtils` |
| Methods that return a command | End in `Cmd` | `clearCmd` |

Match a vendor's capitalization for its products: `CANcoder`, `TalonFX`.

**Avoid abbreviations in names.** Write `context`, not `ctx`, and `velocity`, not `vel`. These are fine:

- The `Cmd` ending and the unit suffixes below
- Short forms everyone knows: `min`, `max`, `sim`, `ID`, `IO`
- Standard math and control symbols: `dt`, `vx`, `kP`
- Names that match WPILib or a vendor: `stdDevs`, `deviceTemp`

## Units

**End the name of every number that has a unit with that unit.** Use one underscore for variables and methods, and two for constants:

```java
double velocity_mps;
double getPosition_tr();
double WHEEL_BASE__m;
```

| Quantity | Suffix |
|---|---|
| Distance | `m` |
| Velocity | `mps` |
| Acceleration | `mps_sq` |
| Angle | `tr` (rotations) |
| Angular velocity | `tps` (rotations per second) |
| Angular acceleration | `tps_sq` |
| Time | `s` |
| Frequency | `Hz` |
| Voltage | `V` |
| Current | `A` |
| Resistance | `Ohm` |
| Temperature | `C` |
| Mass | `kg` |
| Moment of inertia | `kg_sq_m` |

- Use meters and rotations. When a library needs something else, name it: `rad`, `rad_per_s`, `deg`, `ms`.
- Convert with `UnitConversions`, and write measurements in the unit they were taken in: `UnitConversions.inchesToMeters(23.75)`.
- WPILib measures such as `Voltage` carry their own unit, so they don't get a suffix.
- Leave the suffix off numbers without a unit, such as gear ratios and stick inputs.

## Java

- Make fields, local variables and parameters `final` unless they need to change.
- Import classes one at a time. The exception is a static import of a mechanism's constants (`ExampleArmConstants.Inner.*`) or of WPILib's `Units.*`.
- Fail early with a clear message when something is set up wrong, instead of letting the robot run.
- If you suppress a warning, add a comment saying why it's safe when that isn't obvious.

## Constants

- Keep a mechanism's constants in its own `*Constants` file. Only put values in `Constants.java` if the whole robot uses them.
- Put constants that only the mechanism uses in the package-private `Inner` interface. Leave outside it only what other code needs.
- Give a number a name if it's used more than once or its meaning isn't clear.

## Mechanisms

- Extend `IOMechanism` for hardware that commands control, and `IOService` for background code.
- Only IO classes touch hardware. The mechanism works from logged inputs, or replay won't match what happened.
- Read motors with `MotorSignals`, CANcoders with `CANcoderSignals` and CANranges with `CANrangeSignals`.
- Apply device configs through `Phoenix6Utils.tryUntilOk`, so failures are retried and reported.
- Log outputs under the mechanism's `LOG_KEY`.

## Shared code

`frc.lib` must never import from `frc.robot`. If code would work on any robot, put it in `lib`.

## Comments

- Explain why, not what. If the name already says it, skip the comment.
- Describe the code as it is now, not how it used to be. History belongs in commit messages.
- Mark unfinished or untested work with a `TODO` comment and say what's left.
- Use American spelling.

## Field coordinates

The origin is the center of the field, and +X points toward the **blue** alliance wall. Red drivers face 0 degrees and blue drivers face 180 degrees. Use `AllianceUtils` and `FieldUtils` instead of working this out by hand.
