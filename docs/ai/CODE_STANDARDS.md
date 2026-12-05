# Code standards (Java)

## Rules
- Simple, explicit logic. No dense one-liners or chained ternaries.
- Clear, short names: `intakeMotor`, not `im`.
- Each method does one thing and fits on one screen.
- Comments explain why, not what.
- Same file order everywhere: constants, hardware, constructor, commands, private helpers.
- No abstraction unless it is clearly needed.
- A new student should be able to read a file top to bottom.

## Robot rules
- CAN IDs and buses must match HARDWARE.md.
- Set current limits on every motor.
- Apply motor configs once at startup, not in a periodic loop.
- Every mechanism has a safe stop.

- Mechanisms follow the IO structure in LOGGING.md.

## Command example only
This shows naming and layout. It uses the motor directly, so it does not follow the logging structure.

## Example (not compiled; confirm imports against the installed libraries)
```java
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

public class Intake extends SubsystemBase {
    private static final double INTAKE_THROTTLE = 0.5;

    private final TalonFX intakeMotor;

    public Intake(int motorId, CANBus canBus) {
        intakeMotor = new TalonFX(motorId, canBus);
    }

    public Command runIntake() {
        // Stops when the command ends so a released button never leaves rollers spinning.
        return runEnd(this::spinInward, this::stop);
    }

    private void spinInward() {
        intakeMotor.setThrottle(INTAKE_THROTTLE);
    }

    private void stop() {
        intakeMotor.setThrottle(0.0);
    }
}
```
The example leaves out current limits. Add them before running it on a robot.
