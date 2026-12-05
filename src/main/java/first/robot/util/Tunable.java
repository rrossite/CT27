package first.robot.util;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import first.robot.Robot;

/**
 * A bounded double that can be edited through the WPILib 2027 Tunables API
 * while Robot.TUNING is true.
 *
 * <p>When TUNING is false, nothing is published and get() always returns
 * the compiled-in default value.
 *
 * <p>The value is clamped to [min, max] whenever it is read.
 *
 * <p>Tuned values are not saved by this class. Copy good values back into
 * the code when tuning is complete.
 */
public final class Tunable {
    private final double defaultValue;
    private final double min;
    private final double max;
    private final TunableDouble tunable;

    /**
     * @param key name published to the WPILib Tunables system
     * @param defaultValue compiled-in default value
     * @param min minimum allowed value
     * @param max maximum allowed value
     */
    public Tunable(String key, double defaultValue, double min, double max) {
        if (min > max) {
            throw new IllegalArgumentException("min must be <= max");
        }

        this.defaultValue = defaultValue;
        this.min = min;
        this.max = max;

        if (Robot.TUNING) {
            tunable = Tunables.addDouble(key, defaultValue);
        } else {
            tunable = null;
        }
    }

    /** Current value, clamped to the configured range. */
    public double get() {
        if (!Robot.TUNING) {
            return defaultValue;
        }

        double value = tunable.get();

        if (!Double.isFinite(value)) {
            return defaultValue;
        }

        return Math.clamp(value, min, max);
    }

    /**
     * Returns true once after the tunable has been changed.
     *
     * <p>The changed flag is cleared by this method.
     */
    public boolean hasChanged() {
        if (!Robot.TUNING) {
            return false;
        }

        boolean changed = tunable.hasChanged();
        tunable.resetChanged();
        return changed;
    }
}