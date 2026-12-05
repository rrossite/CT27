# Autonomous: PathPlanner and Choreo (checked 2026-11-30)

## Status
| Tool | What we found |
|---|---|
| Choreo | v2027.0.0-alpha-3 pre-release, generates Java for WPILib 2027 alpha 7 |
| PathPlanner | Alpha 7 update merged into its 2027 branch on 2026-09-30. No official release confirmed. |

## Proposed approach (team to confirm)
- Decide which tool owns path creation and which library follows paths. Record it in DECISIONS.md.
- Start with Choreo if PathPlannerLib has no usable 2027 release.

## Rules
- Each auto is built from named commands that also work in teleop.
- Every auto states its starting pose.
- Select autos with the 2027 Selectable or OpMode tools, not SendableChooser.
- Test in simulation, then at low speed, then at full speed.

## Verify before trusting any path
- Field coordinate origin and orientation. WPILib planned a 2027 change.
- Red and blue alliance flipping.

## Fill in
| Item | Value |
|---|---|
| Robot mass, MOI, wheel radius, max speed | TBD |
| Path follower PID gains | TBD |
| Auto routines and priority | TBD after kickoff |
