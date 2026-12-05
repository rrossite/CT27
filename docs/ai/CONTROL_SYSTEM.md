# Control system (last checked 2026-11-29)

These versions are pre-release. Recheck everything at kickoff (January 9, 2027).

## Stack
| Item | Choice |
|---|---|
| Controller | Systemcore |
| Language | Java 25 |
| WPILib | 2027 (alpha when checked) |
| Motor library | Phoenix 6, latest seen 26.70.0-alpha-2 |
| Logging | AdvantageKit v27.0.0-alpha-7 (see LOGGING.md) |
| Autonomous | PathPlanner and Choreo (see AUTONOMOUS.md) |
| Motors | Kraken X60 and X44, both use the `TalonFX` class |
| Command framework | Commands v2 (proposed, confirm with the programming team) |

## Version matching
- Phoenix 6 26.70.0-alpha-2 targets WPILib 2027 alpha 7 on the Alpha/Beta 14 Systemcore image.
- It needs 26.70.x device firmware and does not support roboRIO.
- Do not move to a newer WPILib build until CTRE supports it.

## Changes from 2026 that affect our code
- Java packages moved from `edu.wpi.first` to `org.wpilib`.
- `robotInit()` is removed. Use the `Robot()` constructor.
- Constants and enum values use ALL_CAPS.
- SmartDashboard and SendableChooser APIs are replaced by Telemetry, Tunables and Selectable.
- Every CTRE device constructor needs a `CANBus` object. CAN bus strings and ID-only constructors are gone.
- Create a Systemcore bus with `new CANBus(CANPort)`.
- TalonFX `set` is now `setThrottle`, `get` is `getThrottle`, `setNeutralMode` is `configNeutralMode`.

## Why Commands v2 is proposed
v2 is still supported and familiar. v3 is new and Java only.

## Sources
- https://docs.wpilib.org/es/latest/_sources/docs/yearly-overview/yearly-changelog.rst.txt
- https://api.ctr-electronics.com/changelog.html
