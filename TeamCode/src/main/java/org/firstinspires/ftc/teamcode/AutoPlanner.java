package org.firstinspires.ftc.teamcode;

/**
 * The field map and driving maths for the autonomous OpModes. Plain Java, no robot hardware in here.
 *
 * FIELD FRAME (BIOBUZZ manual, section 9, figures 9-2 / 9-5): origin at the centre of the field, +x toward the BLUE
 * alliance wall (to the audience's right), +y away from the audience. Metres; angles counter-clockwise from +x.
 * Tiles are 24 in: columns A..F from the red wall (x = -72 in) to the blue wall, rows 1..6 from the audience wall.
 * Everything below is written for RED; BLUE is the same turned round the field centre (x, y -> -x, -y).
 *
 *   RED  LOADING ZONE: tile A5, against the red wall (x -72 .. -61 in, y +24 .. +48 in). PARK = partly in it.
 *   BLUE LOADING ZONE: tile F2, against the blue wall.
 *   HIVE frame in the middle (x -24.7 .. +24.7 in, y -19.5 .. +19.5 in); red HIVE pivot at x -10.75 in, blue at
 *   +10.75 in (HIVE centre to centre 21.5 in). At the start the red CELL facing up is on the AUDIENCE side (fig 10-2).
 *
 * TWO STARTS (rule G304: own half, touching a wall, not in the LOADING ZONE, 18 in cube):
 *   START 1 (RED): back flat on the AUDIENCE wall, centred on tile C1 (3rd tile from the red wall: the tile right in
 *          front of the red HIVE), facing away from the audience. This is the BACKBOARD shot (about 1.16 m, almost
 *          straight on; the most consistent one, 3000 rpm / hood 15): it shoots from right there.
 *   START 2 (RED): back flat on the RED ALLIANCE wall, centred on tile A4 (4th tile from the audience: the tile just
 *          on the audience side of the LOADING ZONE tile), facing the blue wall. To shoot it first drives to the
 *          same backboard spot (stopping just off the audience wall), because from A4 the CELL opening faces away.
 *   BLUE: START 1 = far wall, tile D6, facing the audience; START 2 = blue wall, tile F3, facing the red wall.
 *
 * PARK: only ONE CORNER of the robot goes into the LOADING ZONE (about 5 in x 6 in, at the audience end of it), so
 * the rest of the zone is left for our partner.
 *
 * POSITION FROM THE APRILTAGS: the HIVE pivot does not move, so where the HiveTracker sees it (in odometry terms)
 * says how far the odometry is out (start placed a bit wrong, wheel slip). That offset is taken off every position
 * here, so the robot drives to the real LOADING ZONE, not where the odometry thinks it is.
 */
public class AutoPlanner {

    public static final double IN = 0.0254;

    // ---- field (red, inches) ----
    public static final double PIVOT_X_IN = 10.75;                     // red pivot at x = -10.75
    /** Half the robot's length front to back (the start puts its back on the wall). 18 in cube = 9 in. */
    public static final double ROBOT_HALF_LENGTH_IN = 9.0;
    /** Start 1: tile C1 centre, back on the audience wall, facing +y: the backboard shot (1.16 m). */
    public static final double[] START1_IN = {-12.0, -72.0 + ROBOT_HALF_LENGTH_IN, 90.0};
    /** Start 2: tile A4 centre, back on the red wall, facing +x. */
    public static final double[] START2_IN = {-72.0 + ROBOT_HALF_LENGTH_IN, 12.0, 0.0};
    /** Start 2, shooting: drive to the backboard spot first, stopping 1.5 in off the audience wall (about 1.12 m). */
    public static final double[][] SHOT2_ROUTE_IN = {{-40.0, -40.0}, {-12.0, -72.0 + ROBOT_HALF_LENGTH_IN + 1.5}};
    /**
     * Park: only a corner in the zone. The robot centre at (-57, 21) puts its corner 5 in into the zone across
     * (x -66 .. -61) and 6 in along (y 24 .. 30): partly in = PARK, and the rest of the zone is free.
     */
    public static final double[] PARK_IN = {-57.0, 21.0};
    /** From the backboard spot (start 1, or start 2 after shooting): over to column B (clear of the HIVE frame), up it, into the corner. */
    public static final double[][] PARK_ROUTE_1_IN = {{-46.0, -52.0}, {-48.0, 16.0}, PARK_IN};
    /** From start 2 without shooting: the zone is right next to it. */
    public static final double[][] PARK_ROUTE_2_IN = {PARK_IN};
    /** From the start-2 shot spot. */
    public static final double[][] PARK_ROUTE_SHOT2_IN = PARK_ROUTE_1_IN;

    // ---- driving ----
    public static final double KP = 2.2;              // power per metre of error
    public static final double MAX_POWER = 0.55, MIN_POWER = 0.12;
    public static final double KH = 1.6;              // turn power per radian of heading error
    public static final double MAX_TURN = 0.35;
    public static final double PASS_M = 0.10;         // a point on the way counts as reached this close
    public static final double ARRIVE_M = 0.035;      // the last point: this close = there
    public static final double LEG_TIMEOUT_S = 4.5;

    // ---- position from the tags ----
    public static final double MAX_FIX_M = 0.50;      // a bigger correction than this is taken as a bad reading
    public static final double FIX_GAIN = 0.15;       // per update: smooth, no jumps

    private final boolean red, start2;
    private final double startX, startY, startHeading;
    private double[][] route = new double[0][];
    private double fixX = 0.0, fixY = 0.0;           // odometry error (odometry frame), from the HIVE
    private boolean fixed = false;
    private int leg = 0;
    private double legStart = Double.NaN;

    public AutoPlanner(boolean red, boolean start2) {
        this.red = red;
        this.start2 = start2;
        double[] s = start2 ? START2_IN : START1_IN;
        double[] p = field(s[0], s[1]);
        startX = p[0];
        startY = p[1];
        startHeading = wrap(Math.toRadians(s[2]) + (red ? 0.0 : Math.PI));
    }

    /** Red inches -> our alliance's field metres. */
    private double[] field(double xIn, double yIn) {
        double k = red ? IN : -IN;
        return new double[]{xIn * k, yIn * k};
    }

    private double[][] fieldRoute(double[][] in) {
        double[][] r = new double[in.length][];
        for (int i = 0; i < in.length; i++) r[i] = field(in[i][0], in[i][1]);
        return r;
    }

    /** Route to the shooting spot (empty: shoots from the start). */
    public double[][] shotRoute() {
        return start2 ? fieldRoute(SHOT2_ROUTE_IN) : new double[0][];
    }

    /** Route to park; shot = it went to the shooting spot first. */
    public double[][] parkRoute(boolean shot) {
        return fieldRoute(!start2 ? PARK_ROUTE_1_IN : shot ? PARK_ROUTE_SHOT2_IN : PARK_ROUTE_2_IN);
    }

    /** Drive this route next (field metres). */
    public void setRoute(double[][] r) {
        route = r;
        leg = 0;
        legStart = Double.NaN;
    }

    public boolean isRed() {
        return red;
    }

    public boolean isStart2() {
        return start2;
    }

    public double[][] route() {
        return route;
    }

    public double startX() {
        return startX;
    }

    public double startY() {
        return startY;
    }

    public double startHeading() {
        return startHeading;
    }

    /** Our HIVE's pivot on the field. */
    public double pivotFieldX() {
        return (red ? -PIVOT_X_IN : PIVOT_X_IN) * IN;
    }

    /**
     * The HiveTracker's pivot, in odometry terms (only when it knows it). Where the pivot SHOULD be, from the start
     * position, minus where it IS gives the odometry's error, which is then taken off.
     */
    public void updateFix(double pivotOdoX, double pivotOdoY) {
        double[] exp = fieldToOdoRaw(pivotFieldX(), 0.0);
        double ex = pivotOdoX - exp[0], ey = pivotOdoY - exp[1];
        if (Double.isNaN(ex) || Double.isNaN(ey) || Math.hypot(ex, ey) > MAX_FIX_M) {
            return;
        }
        if (!fixed) {
            fixX = ex;
            fixY = ey;
            fixed = true;
        } else {
            fixX += FIX_GAIN * (ex - fixX);
            fixY += FIX_GAIN * (ey - fixY);
        }
    }

    public boolean isFixed() {
        return fixed;
    }

    public double fixM() {
        return Math.hypot(fixX, fixY);
    }

    /** Odometry (x forward, y left at the start) -> field, without the tag fix. */
    private double[] odoToFieldRaw(double ox, double oy) {
        double c = Math.cos(startHeading), s = Math.sin(startHeading);
        return new double[]{startX + c * ox - s * oy, startY + s * ox + c * oy};
    }

    private double[] fieldToOdoRaw(double fx, double fy) {
        double c = Math.cos(startHeading), s = Math.sin(startHeading), dx = fx - startX, dy = fy - startY;
        return new double[]{c * dx + s * dy, -s * dx + c * dy};
    }

    /** Where the robot really is on the field (tag fix applied): {x, y, heading}. */
    public double[] fieldPose(double ox, double oy, double oh) {
        double[] p = odoToFieldRaw(ox - fixX, oy - fixY);
        return new double[]{p[0], p[1], wrap(startHeading + oh)};
    }

    public int leg() {
        return leg;
    }

    public boolean isDone() {
        return leg >= route.length;
    }

    /**
     * One loop of driving the route. Returns {forward, strafe (+ = right), turn (+ = clockwise)} drive powers;
     * all 0 once at the end. The robot keeps its start heading the whole way (the turret does the aiming).
     */
    public double[] drive(double t, double ox, double oy, double oh) {
        if (isDone()) {
            return new double[]{0.0, 0.0, 0.0};
        }
        if (Double.isNaN(legStart)) legStart = t;
        double[] p = fieldPose(ox, oy, oh);
        boolean last = leg == route.length - 1;
        double ex = route[leg][0] - p[0], ey = route[leg][1] - p[1], dist = Math.hypot(ex, ey);
        if (dist < (last ? ARRIVE_M : PASS_M) || t - legStart > LEG_TIMEOUT_S) {
            leg++;
            legStart = t;
            return isDone() ? new double[]{0.0, 0.0, 0.0} : drive(t, ox, oy, oh);
        }
        // on the way to a pass-through point keep going at full speed; slow down only for the last one
        double power = last ? Math.max(MIN_POWER, Math.min(MAX_POWER, KP * dist)) : MAX_POWER;
        double h = p[2];
        double fwd = (ex * Math.cos(h) + ey * Math.sin(h)) / dist * power;
        double left = (-ex * Math.sin(h) + ey * Math.cos(h)) / dist * power;
        double turn = -Math.max(-MAX_TURN, Math.min(MAX_TURN, KH * wrap(startHeading - h)));
        return new double[]{fwd, -left, turn};
    }

    /** Tile name of a field position, for the screen: "B1" etc. */
    public static String tile(double x, double y) {
        int col = (int) Math.floor((x / IN + 72.0) / 24.0), row = (int) Math.floor((y / IN + 72.0) / 24.0);
        col = Math.max(0, Math.min(5, col));
        row = Math.max(0, Math.min(5, row));
        return "" + (char) ('A' + col) + (row + 1);
    }

    public static double wrap(double a) {
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }
}
