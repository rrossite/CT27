# Logging: AdvantageKit (checked 2026-11-30)

## Version
- AdvantageKit v27.0.0-alpha-7, for WPILib 2027 alpha 7 and Systemcore image 14 or newer.
- Only the skeleton template is available for 2027.
- View logs in AdvantageScope.

## Structure
- The robot class extends `LoggedRobot`.
- Each mechanism has an IO interface, a real TalonFX implementation and a simulation implementation.
- Subsystem logic reads hardware only through logged inputs, so log replay gives the same result.
- This extra layer is intentional. It is needed for replay and simulation.

## Log for every motor
Position, velocity, applied voltage, supply current, stator current, temperature, connected status.

## Also log
Setpoints, robot pose, target pose in auto, active command, battery voltage.

## Open items
- Console output may lag by about 250 ms.
- Whether we also keep Phoenix hoot logs: TBD

## What the code logs today (2026-12-12)
The AdvantageKit structure above is not in the code yet. The robot still uses `TimedRobot`.

| File | Started by | Contains |
|---|---|---|
| `.wpilog` | WPILib `DataLogManager` | Everything in NetworkTables, console output, enable state, joysticks |
| `.hoot` | CTRE `SignalLogger` | CTRE device signals, swerve `DriveState`, SysId state |

Both are saved to a USB drive if one is plugged in, otherwise to the Systemcore.

| NetworkTables path | Contents |
|---|---|
| `/Telemetry/Swerve/DriveState` | Pose, robot velocity, module states and targets, odometry timing |
| `/Telemetry/Swerve/Pose` | Field drawing |
| `/Telemetry/Swerve/Modules/FL, FR, BL, BR` | Angles, velocity, targets, current, voltage, temperature, faults, connected |
| `/Telemetry/Swerve/Gyro` | Gyro acceleration and yaw rate, next to the wheel-based values |
| `/Telemetry/Swerve/GoalPose` | Drive-to-pose goal |
| `/Telemetry/Swerve/TotalSupplyCurrent (A)` | All drive and steer motors |
| `/Telemetry/Robot` | Battery, brownout, CPU temperature, CAN health |
| `/Telemetry/Commands` | Commands that are running |
| `/Telemetry/Vision` | Per camera: status, estimated pose, accept or reject reason, measurement age |
| `/Telemetry/LED` | PWM value sent to the LED controller |
| `/Telemetry/Tune/Out` | Tuning plots (only when `Robot.TUNING` and no FMS) |
| `/Tunables` | Auto selection and tuning values |

Naming: `PascalCase`, with the unit in parentheses. `Tune/Out` and `Tunables` keep their older names.
