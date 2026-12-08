package org.firstinspires.ftc.teamcode;

import java.util.Map;
import java.util.TreeMap;

/**
 * The shot math: distance to the CELL opening -> hood angle and flywheel rpm. Plain Java, no robot hardware in here.
 *
 *   1. hoodFor(distance): a fixed curve through the CLOSE / MID / FAR hood angles.
 *   2. ballSpeed(distance): the launch speed that puts the ball through the middle of the opening at that hood angle,
 *      with air drag and backspin lift. Worked out once when the robot starts, then looked up.
 *   3. rpm = ball speed / (wheel surface speed per rpm x RATIO).
 *
 * RATIO (ball speed / wheel surface speed) is the one thing that cannot be calculated: it depends on grip, squish and
 * how stiff the back roller is. It is measured with "Auto Shot Test" at two or more distances and saved on the hub.
 */
public class ShotModel {

    // ---- shooter (from the robot's CAD) ----
    public static final double WHEEL_DIAMETER_M = 0.072;
    /** Height the ball leaves at. It is taken to leave right above the turret axis. */
    public static final double EXIT_HEIGHT_M = 0.37;
    /** Used until a ratio has been measured. */
    public static final double DEFAULT_RATIO = 0.45;
    /**
     * Wall-mark tests on the robot (2026-12-02), as rpm added to what DEFAULT_RATIO asks for: {distance m, extra rpm}.
     * Used as starting points; a value saved with "Auto Shot Test" (Back + LB) at the same distance replaces one.
     */
    private static final double[][] TESTED = {{0.60, 400.0}, {1.00, 0.0}};
    public static final double MIN_RATIO = 0.25, MAX_RATIO = 0.80;
    /**
     * Shots that went in on the robot, built in: {distance m, hood deg, rpm}. Shots saved in "Auto Shot Test" are added to
     * these (one saved within 4 cm replaces it). 1.16 m = robot backed against the audience wall right in front of the HIVE.
     */
    private static final double[][] BUILT_IN_SHOTS = {{1.16, 15.0, 3000.0}};   // 2026-12-05: the backboard shot, the most consistent one

    // ---- POLLEN: AndyMark's listed weight; drag and lift are pickleball values, not measured on these balls ----
    public static final double BALL_MASS_KG = 0.0249;
    public static final double BALL_RADIUS_M = 2.8 * 0.0254 / 2.0;
    public static final double DRAG = 0.45, LIFT = 0.20;
    private static final double AIR_DENSITY = 1.2, GRAVITY = 9.81;

    /** Distances (turret axis -> under the middle of the opening) the model covers. */
    public static final double MIN_DISTANCE_M = 0.45, MAX_DISTANCE_M = 2.00;
    /** Hood curve, metres -> hood degrees: straight lines between these points. */
    private static final double[] HOOD_AT_M = {0.45, 0.60, 1.00, 1.35, 2.00};
    private static final double[] HOOD_DEG = {8.5, 11.0, 17.0, 21.0, 27.0};

    private static final double STEP_M = 0.05;
    private static final double DT = 0.001;

    private final double[] speed, flight;
    private final TreeMap<Double, Double> ratios = new TreeMap<>();
    /** Shots tuned on the robot: distance -> {hood deg, rpm}. When there are any, they win over the calculation. */
    private final TreeMap<Double, double[]> tuned = new TreeMap<>();

    public ShotModel() {
        int n = (int) Math.round((MAX_DISTANCE_M - MIN_DISTANCE_M) / STEP_M) + 1;
        speed = new double[n];
        flight = new double[n];
        for (int i = 0; i < n; i++) {
            double d = MIN_DISTANCE_M + i * STEP_M;
            speed[i] = solveSpeed(d, hoodFor(d));
            flight[i] = heightAt(d, hoodFor(d), speed[i], DT)[2];
        }
        for (double[] t : TESTED) {
            double base = rpmFromSpeed(ballSpeed(t[0]), DEFAULT_RATIO);
            putRatio(t[0], ratioFromRpm(t[0], base + t[1]));
        }
        for (double[] s : BUILT_IN_SHOTS) {
            putTuned(s[0], s[1], s[2]);
        }
    }

    public static boolean inRange(double distance) {
        return distance >= MIN_DISTANCE_M && distance <= MAX_DISTANCE_M;
    }

    public static double hoodFor(double distance) {
        int last = HOOD_AT_M.length - 1;
        if (distance <= HOOD_AT_M[0]) return HOOD_DEG[0];
        for (int i = 1; i <= last; i++) {
            if (distance <= HOOD_AT_M[i]) {
                double t = (distance - HOOD_AT_M[i - 1]) / (HOOD_AT_M[i] - HOOD_AT_M[i - 1]);
                return HOOD_DEG[i - 1] + t * (HOOD_DEG[i] - HOOD_DEG[i - 1]);
            }
        }
        return HOOD_DEG[last];
    }

    /** Launch speed, m/s, for a distance (clipped to the range the model covers). */
    public double ballSpeed(double distance) {
        return lookUp(speed, distance);
    }

    /** Seconds the ball is in the air. */
    public double flightTime(double distance) {
        return lookUp(flight, distance);
    }

    private static double lookUp(double[] table, double distance) {
        double d = Math.max(MIN_DISTANCE_M, Math.min(MAX_DISTANCE_M, distance));
        double at = (d - MIN_DISTANCE_M) / STEP_M;
        int i = Math.min((int) at, table.length - 2);
        return table[i] + (at - i) * (table[i + 1] - table[i]);
    }

    public double rpmFor(double distance) {
        return rpmFromSpeed(ballSpeed(distance), ratioAt(distance));
    }

    public static double rpmFromSpeed(double ballSpeed, double ratio) {
        return ballSpeed / ratio * 60.0 / (Math.PI * WHEEL_DIAMETER_M);
    }

    /** The ratio that would make the model ask for exactly this rpm at this distance. */
    public double ratioFromRpm(double distance, double rpm) {
        return ballSpeed(distance) / (rpm / 60.0 * Math.PI * WHEEL_DIAMETER_M);
    }

    // ---- measured ratios ----

    /** Measured ratio at a distance: straight lines between the measured points, flat outside them. */
    public double ratioAt(double distance) {
        if (ratios.isEmpty()) return DEFAULT_RATIO;
        Map.Entry<Double, Double> lo = ratios.floorEntry(distance), hi = ratios.ceilingEntry(distance);
        if (lo == null) return hi.getValue();
        if (hi == null) return lo.getValue();
        if (hi.getKey().equals(lo.getKey())) return lo.getValue();
        double t = (distance - lo.getKey()) / (hi.getKey() - lo.getKey());
        return lo.getValue() + t * (hi.getValue() - lo.getValue());
    }

    public void putRatio(double distance, double ratio) {
        if (ratio >= MIN_RATIO && ratio <= MAX_RATIO) {
            ratios.put(distance, ratio);
        }
    }

    // ---- tuned shots (hood AND rpm, saved from "Auto Shot Test") ----

    /** A shot that went in. Any shot already within 4 cm of it is replaced, so two near-identical distances never fight. */
    public void putTuned(double distance, double hoodDeg, double rpm) {
        tuned.subMap(distance - 0.04, true, distance + 0.04, true).clear();
        tuned.put(distance, new double[]{hoodDeg, rpm});
    }

    public int tunedPoints() {
        return tuned.size();
    }

    /**
     * {hood, rpm} to shoot with at this distance. Between two tuned shots: a straight line between them. Beyond the
     * nearest one: that shot, changed the way the calculation changes with distance (hood + the curve's change, rpm x
     * the calculation's ratio). With no tuned shots: the calculation.
     */
    public double[] shotFor(double distance) {
        if (tuned.isEmpty()) {
            return new double[]{hoodFor(distance), rpmFor(distance)};
        }
        Map.Entry<Double, double[]> lo = tuned.floorEntry(distance), hi = tuned.ceilingEntry(distance);
        if (lo != null && hi != null) {
            if (hi.getKey().equals(lo.getKey())) return lo.getValue().clone();
            double f = (distance - lo.getKey()) / (hi.getKey() - lo.getKey());
            return new double[]{lo.getValue()[0] + f * (hi.getValue()[0] - lo.getValue()[0]),
                    lo.getValue()[1] + f * (hi.getValue()[1] - lo.getValue()[1])};
        }
        Map.Entry<Double, double[]> p = lo != null ? lo : hi;
        double d0 = p.getKey();
        return new double[]{p.getValue()[0] + hoodFor(distance) - hoodFor(d0),
                p.getValue()[1] * rpmFor(distance) / rpmFor(d0)};
    }

    public int measuredPoints() {
        return ratios.size();
    }

    // ---- flight ----

    /** When the ball is this far away: {height (NaN if it never gets there), vertical speed, seconds in the air}. */
    static double[] heightAt(double distance, double hoodDeg, double v, double dt) {
        double a = Math.toRadians(90.0 - hoodDeg);
        double time = 0.0, x = 0.0, z = EXIT_HEIGHT_M, vx = v * Math.cos(a), vz = v * Math.sin(a);
        double k = 0.5 * AIR_DENSITY * Math.PI * BALL_RADIUS_M * BALL_RADIUS_M / BALL_MASS_KG;
        while (z > -1.0) {
            double s = Math.hypot(vx, vz);
            double ax = -k * s * (DRAG * vx + LIFT * vz);
            double az = -GRAVITY - k * s * (DRAG * vz - LIFT * vx);
            double nx = x + vx * dt + 0.5 * ax * dt * dt, nz = z + vz * dt + 0.5 * az * dt * dt;
            if (nx >= distance) {
                double t = (distance - x) / (nx - x);
                return new double[]{z + t * (nz - z), vz + t * az * dt, time + t * dt};
            }
            if (nx <= x && vz < 0) break;
            x = nx;
            z = nz;
            vx += ax * dt;
            vz += az * dt;
            time += dt;
        }
        return new double[]{Double.NaN, -1.0, time};
    }

    private static double solveSpeed(double distance, double hoodDeg) {
        double lo = 1.0, hi = 12.0;
        for (int i = 0; i < 24; i++) {
            double mid = 0.5 * (lo + hi);
            double z = heightAt(distance, hoodDeg, mid, DT)[0];
            if (Double.isNaN(z) || z < HiveTracker.OPENING_HEIGHT_M) lo = mid;
            else hi = mid;
        }
        return 0.5 * (lo + hi);
    }
}
