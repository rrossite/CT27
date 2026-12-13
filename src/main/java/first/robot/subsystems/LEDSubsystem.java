package first.robot.subsystems;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.drivers.motor.PWMSparkMax;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.Commands;

/*
 * INTENDED BEHAVIOR - do not change without a team decision (see docs/ai/DECISIONS.md):
 *  - While disabled, the robot stops outputting PWM, so the controller falls back to its own
 *    default pattern. Do not try to drive the LEDs while disabled.
 *  - While enabled, an alert lasts only as long as something keeps requesting it.
 */
public class LEDSubsystem extends SubsystemBase {
    // CT26 LED controller connected to PWM port 0
    // LED patterns work similar to Blinkin

    //Purple Chaser	        Default         1000us (case 1) Spark value -0.99
    //Purple Flashing	                    1100us (case 2) Spark value -0.79
    //Rainbow Chaser	    	            1200us (case 3) Spark value -0.59
    //Yellow Fast Chaser		            1300us (case 4) Spark value -0.39
    //Yellow/Red Chaser	    	            1400us (case 5) Spark value -0.19
    //Yellow/Blue Chaser		            1500us (case 6) Spark value 0
    //White	Fast Flashing	                1600us (case 7) Spark value 0.19
    //White	Flashing		                1700us (case 8) Spark value 0.39
    //Red Flashing		                    1800us (case 9) Spark value 0.59

    private final PWMSparkMax blinkin = new PWMSparkMax(0);

    public enum LEDState {
        ENDGAME_ALERT(1),
        INTAKE_DEPLOYED(2),
        DEFAULT_LED(3);

        public final int priority;
        LEDState(int priority) {this.priority = priority; }
    }

    private LEDState currentState = LEDState.DEFAULT_LED;

    public void requestState(LEDState newState) {
        if (newState.priority <= currentState.priority) {
            currentState = newState;
        }
    }

    public Command requestStateCommand(LEDState state) {
        return Commands.run(() -> requestState(state));
    }
    
    @Override
    public void periodic() {
        switch(currentState) {
            case ENDGAME_ALERT -> blinkin.setThrottle(0.59);       //Red flashing
            case INTAKE_DEPLOYED -> blinkin.setThrottle(-0.79);    //Purple flashing
            case DEFAULT_LED -> blinkin.setThrottle(-0.99);        //Purple chasher
        }

        // Why: without this reset a finished alert would stay latched, because requestState()
        // only ever accepts an equal or higher priority
        currentState = LEDState.DEFAULT_LED;

        Telemetry.log("LED/PWM Speed Output", blinkin.getThrottle());
    }
}

