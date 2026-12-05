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
