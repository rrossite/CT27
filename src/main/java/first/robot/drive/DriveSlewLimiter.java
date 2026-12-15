package first.robot.drive;

/**
 * Limits how fast the drive command may change, counting translation and rotation together.
 *
 * <p>Every wheel has one grip and current budget that both motions share. Each limit below is what
 * the robot can do with that motion alone. When the driver asks for both at once, each gets a share:
 * <pre>
 *   translation change / translation limit + rotation change / rotation limit &lt;= 1
 * </pre>
 */
public class DriveSlewLimiter {
    private double maxTranslationAccel; // meters per second squared
    private double maxRotationAccel;    // radians per second squared

    // Last output
    private double velocityX;
    private double velocityY;
    private double rotationalRate;
    private long lastNanos;

    public DriveSlewLimiter(double maxTranslationAccel, double maxRotationAccel) {
        this.maxTranslationAccel = maxTranslationAccel;
        this.maxRotationAccel = maxRotationAccel;
        reset(0, 0, 0);
    }

    public void setLimits(double maxTranslationAccel, double maxRotationAccel) {
        this.maxTranslationAccel = maxTranslationAccel;
        this.maxRotationAccel = maxRotationAccel;
    }

    public void reset(double velocityX, double velocityY, double rotationalRate) {
        this.velocityX = velocityX;
        this.velocityY = velocityY;
        this.rotationalRate = rotationalRate;
        this.lastNanos = System.nanoTime();
    }

    /** For when something else is steering rotation, so this limiter only has to follow it. */
    public void followRotation(double measuredRotationalRate) {
        this.rotationalRate = measuredRotationalRate;
    }

    /** Moves the output toward the target without exceeding the shared acceleration budget. */
    public void calculate(double targetX, double targetY, double targetRotationalRate) {
        long now = System.nanoTime();
        double dt = Math.min((now - lastNanos) * 1e-9, 0.1); // clamp in case of a long gap
        if (dt <= 0) {
            return;
        }
        lastNanos = now;

        double changeX = targetX - velocityX;
        double changeY = targetY - velocityY;
        double changeRotation = targetRotationalRate - rotationalRate;

        double translationShare = Math.hypot(changeX, changeY) / (maxTranslationAccel * dt);
        double rotationShare = Math.abs(changeRotation) / (maxRotationAccel * dt);
        double budgetUsed = translationShare + rotationShare;

        // Scale both by the same amount so neither motion gets ahead of the other
        double fraction = 1.0;
        if (budgetUsed > 1.0) {
            fraction = 1.0 / budgetUsed;
        }

        velocityX += changeX * fraction;
        velocityY += changeY * fraction;
        rotationalRate += changeRotation * fraction;
    }

    public double getVelocityX() {
        return velocityX;
    }

    public double getVelocityY() {
        return velocityY;
    }

    public double getRotationalRate() {
        return rotationalRate;
    }
}
