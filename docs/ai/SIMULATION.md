# Simulation

## Goal
Every mechanism and auto runs on a laptop before it runs on the robot.

## Setup
- Each AdvantageKit IO interface has a simulation implementation.
- Use WPILib physics models. Kraken X60 and X44 have different motor models.
- Run with the WPILib simulate command in VS Code and view in AdvantageScope.

## Check before using the real robot
- Mechanisms move the correct direction and stop at limits.
- Autos start at the right pose on both alliances.
- No errors in the console.

## Limits
Simulation does not show friction, backlash, wiring faults or CAN problems accurately.

## Model values
| Mechanism | Motor | Gear ratio | Mass or inertia | Travel limits |
|---|---|---|---|---|
| TBD | TBD | TBD | TBD | TBD |
