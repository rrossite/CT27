package first.robot.drive;

/** Limits the magnitude of the change in a 2D velocity vector per second. */
public class VectorSlewLimiter {
    private double rate;          // max change in vector magnitude, units per second
    private double x, y;          // last output
    private long lastNanos;

    public VectorSlewLimiter(double rate) {
        this.rate = rate;
        reset(0, 0);
    }

    public void setRate(double rate) {
        this.rate = rate;
    }

    public void reset(double x, double y) {
        this.x = x;
        this.y = y;
        this.lastNanos = System.nanoTime();
    }

    /** Moves the output toward the target without changing it faster than rate (vector magnitude). */
    public void calculate(double targetX, double targetY) {
        long now = System.nanoTime();
        double dt = Math.min((now - lastNanos) * 1e-9, 0.1); // clamp in case of a long gap
        lastNanos = now;

        double dx = targetX - x;
        double dy = targetY - y;
        double dist = Math.hypot(dx, dy);
        double maxStep = rate * dt;

        if (dist <= maxStep || dist < 1e-9) {
            x = targetX;
            y = targetY;
        } else {
            double scale = maxStep / dist;
            x += dx * scale;
            y += dy * scale;
        }
    }

    public double getX() { return x; }
    public double getY() { return y; }
}