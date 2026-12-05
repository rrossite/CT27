# Tuning

## Order
1. Check motor direction, sensor direction, gear ratio and current limits.
2. Find kS and kG (if gravity matters).
3. Find kV, then kA if needed (SysId can help).
4. Add kP, then kD only if needed. Add kI last, if at all.
5. Add motion profile limits for position mechanisms.

## Safety
- Mechanism secured, people clear, one person ready to disable.
- Start with low output and soft limits.

## Rules
- Change one value at a time and check the log.
- Gains from simulation are only a starting point.
- Gain units depend on the control request type. Note the type with each gain.

## Results
| Mechanism | Date | Control type | kS | kG | kV | kA | kP | kI | kD | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| TBD | | | | | | | | | | |
