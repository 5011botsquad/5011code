package org.firstinspires.ftc.teamcode;

/**
 * Turns the auto-aim's raw turret target (which jumps a little with every camera frame) into a smooth moving setpoint
 * for the turret's PID, so the turret glides instead of jerking. Plain Java, no robot hardware in here.
 *
 *   1. camera jitter is smoothed out (NOISE_TAU_S);
 *   2. the setpoint chases the smoothed target with a speed limit: SLOW_DEG_S for normal tracking,
 *      FAST_DEG_S only for big swings (more than FAST_ABOVE_DEG away, e.g. going round the other way at a limit);
 *   3. it speeds up and slows down gently (ACCEL), and always slows in time not to overshoot.
 */
public class TurretSmoother {

    public static final double NOISE_TAU_S = 0.08;
    /** How quickly a leftover error is closed, 1/s: 8 = a 10 deg error is closed at 80 deg/s. */
    public static final double GAIN = 8.0;
    public static final double SLOW_DEG_S = 120.0, FAST_DEG_S = 450.0, FAST_ABOVE_DEG = 40.0;
    public static final double ACCEL_DEG_S2 = 600.0, FAST_ACCEL_DEG_S2 = 1500.0;
    /** Small leftover errors are ignored when the target is not moving (stops hunting on the gear slack). */
    public static final double DEADBAND_DEG = 0.7;
    private static final double RATE_TAU_S = 0.15;

    private double smoothed = Double.NaN, lastSmoothed = Double.NaN;
    private double setpoint = Double.NaN, speed = 0.0, targetRate = 0.0;
    private boolean fast = false;

    /** Start from where the turret is now (call when auto-aim takes over the turret). */
    public void reset(double turretDeg) {
        smoothed = lastSmoothed = setpoint = turretDeg;
        speed = targetRate = 0.0;
        fast = false;
    }

    public boolean isStarted() {
        return !Double.isNaN(setpoint);
    }

    /**
     * @param target where the turret should point now, degrees, already chosen inside the turret's range
     * @param dt     seconds since the last call
     */
    public void update(double target, double dt) {
        if (Double.isNaN(setpoint)) {
            reset(target);
        }
        dt = Math.max(1e-3, Math.min(dt, 0.1));
        // a jump of more than FAST_ABOVE_DEG (going round the other way) is taken as it is, not smoothed
        if (Math.abs(target - smoothed) > FAST_ABOVE_DEG) {
            smoothed = lastSmoothed = target;
            targetRate = 0.0;
        } else {
            smoothed += (target - smoothed) * Math.min(1.0, dt / NOISE_TAU_S);
            double rate = (smoothed - lastSmoothed) / dt;
            targetRate += (rate - targetRate) * Math.min(1.0, dt / RATE_TAU_S);
            lastSmoothed = smoothed;
        }

        double error = smoothed - setpoint;
        fast = Math.abs(error) > FAST_ABOVE_DEG || (fast && Math.abs(error) > 10.0);
        double maxSpeed = fast ? FAST_DEG_S : SLOW_DEG_S;
        double accel = fast ? FAST_ACCEL_DEG_S2 : ACCEL_DEG_S2;

        double chase;
        if (Math.abs(error) < DEADBAND_DEG && Math.abs(targetRate) < 2.0) {
            chase = 0.0;
        } else {
            // never faster than lets it stop at the target: v = sqrt(2 a d)
            chase = Math.copySign(Math.min(GAIN * Math.abs(error), Math.sqrt(2.0 * accel * Math.abs(error))), error);
        }
        double wanted = Math.max(-maxSpeed, Math.min(maxSpeed, targetRate + chase));
        double step = accel * dt;
        speed += Math.max(-step, Math.min(step, wanted - speed));
        double next = setpoint + speed * dt;
        // do not run past the target while closing on it
        if ((error > 0 && next > smoothed && targetRate <= 0) || (error < 0 && next < smoothed && targetRate >= 0)) {
            next = smoothed;
            speed = targetRate;
        }
        setpoint = next;
    }

    /** Where the turret should be this loop, degrees. */
    public double setpoint() {
        return setpoint;
    }

    /** How fast the setpoint is moving, deg/s (for the turret's feed-forward). */
    public double speed() {
        return speed;
    }

    public boolean isFast() {
        return fast;
    }
}
