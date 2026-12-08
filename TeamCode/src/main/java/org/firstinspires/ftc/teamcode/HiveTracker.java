package org.firstinspires.ftc.teamcode;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Iterator;
import java.util.List;

/**
 * Where our HIVE is, worked out from the Limelight and carried by the odometry. Plain Java, no robot hardware in here.
 *
 * WHY NOT MEGATAG: every BIOBUZZ tag is on the bottom of a CELL, and the CELLs move when the HIVE tips, so there is no
 * fixed tag map. What does NOT move is the HIVE's PIVOT. So this tracks the pivot and the HIVE's direction in the
 * odometry's frame (they only drift as fast as the odometry does, and every good camera frame corrects that), plus
 * which of our two CELLs is up.
 *
 * Only tag POSITIONS from the camera are used (camera space: x right, y down, z forward, metres), not tag angles:
 *   - the tags' HEIGHT above the tiles says whether that CELL is up (1.27 m) or down (0.91 m);
 *   - the line through two tags of one cluster gives the HIVE's direction (needs two tags at least once);
 *   - a tag's place in its cluster then gives the pivot, even from a single tag.
 *
 * Frames: odometry frame, metres, x forward and y left at the last reset, angles counter-clockwise.
 */
public class HiveTracker {

    private static final double IN = 0.0254;

    // ---- HIVE geometry: BIOBUZZ manual TU11 figures 9-9 and 9-11, tag places from the SDK's BIOBUZZ tag library ----
    private static final double TILT = Math.toRadians(30.0);      // not printed in the manual
    private static final double PIVOT_HEIGHT = 43.95 * IN;
    private static final double ARM = 42.91 / 2.0 * IN;           // pivot to the plane of the opening, HIVE level
    private static final double OPENING_BOTTOM = -1.3 * IN;       // scaled off the drawing: opening's lower edge vs the pivot
    private static final double OPENING_MID = OPENING_BOTTOM + 7.0 * IN;
    private static final double TAG_ARM = ARM - 7.1874 * IN;      // SDK: tags are 7.1874 in back from the opening ...
    private static final double TAG_LEVEL = OPENING_BOTTOM + 5.56 * IN - 5.622 * IN;   // ... and 5.622 in below its centroid
    /** Place of tags n, n+1, n+2, n+3 along the cluster. */
    private static final double[] TAG_X = {-6.5 * IN, -2.75 * IN, 2.75 * IN, 6.5 * IN};

    public static final double OPENING_HEIGHT_M = PIVOT_HEIGHT + ARM * Math.sin(TILT) + OPENING_MID * Math.cos(TILT);
    public static final double OPENING_OUT_M = ARM * Math.cos(TILT) - OPENING_MID * Math.sin(TILT);
    public static final double TAG_UP_HEIGHT_M = PIVOT_HEIGHT + TAG_ARM * Math.sin(TILT) + TAG_LEVEL * Math.cos(TILT);
    public static final double TAG_DOWN_HEIGHT_M = PIVOT_HEIGHT - TAG_ARM * Math.sin(TILT) + TAG_LEVEL * Math.cos(TILT);
    private static final double TAG_UP_OUT = TAG_ARM * Math.cos(TILT) - TAG_LEVEL * Math.sin(TILT);
    private static final double TAG_DOWN_OUT = TAG_ARM * Math.cos(TILT) + TAG_LEVEL * Math.sin(TILT);

    // ---- robot geometry ----
    /** Turret axis is this far in front of the robot's centre. */
    public static final double TURRET_FORWARD_M = 0.043;
    /** Camera is this far in front of the turret axis; it turns with the turret. */
    public static final double CAMERA_FORWARD_M = 0.103;
    public static final double CAMERA_HEIGHT_M = 0.355;
    public static final double CAMERA_PITCH_DEG = 45.0;

    // ---- filter ----
    /**
     * Up or down is told from the tags' height, with a gap between: up 1.15 .. 1.55 m (1.27 exactly), down 0.70 .. 1.02 m
     * (0.91). In the gap (about 1.08 when the HIVE is level, half way through a tip) the frame is not used.
     * 2026-12-02: was +-0.10 round each; close up the camera read 1.35 .. 1.44 and threw most frames away.
     */
    public static final double UP_MIN_M = 1.10, UP_MAX_M = 1.55, DOWN_MIN_M = 0.70, DOWN_MAX_M = 1.02;   // 2026-12-04: real HIVE read 1.19 at 1.3 m, so up starts at 1.10 (level HIVE is ~1.08)
    /** Camera readings further than this from the estimate are ignored, unless REJECTS_TO_RESET in a row disagree. */
    public static final double JUMP_M = 0.30, JUMP_DEG = 30.0;
    public static final int REJECTS_TO_RESET = 10;
    public static final double PIVOT_GAIN = 0.08, YAW_GAIN = 0.04;
    /** A tip is believed after this many frames in a row. */
    public static final int FRAMES_TO_TIP = 3;
    /** Frames needed before aiming at all, so one bad early frame cannot swing the turret away from the tags. */
    public static final int FRAMES_TO_AIM = 5, DIRECTION_FRAMES_TO_AIM = 3;
    public static final double MAX_TAG_RANGE_M = 2.8;
    private static final double HISTORY_S = 0.6;
    /** Inside this much of the picture (it is 54.5 x 42 deg) the tags are certain to be seen. */
    private static final double SURE_VIEW_H_DEG = 20.0, SURE_VIEW_V_DEG = 16.0;
    private static final double VELOCITY_WINDOW_S = 0.08;
    /** Share of the robot's speed the ball still carries on average over its flight (air drag takes the rest). */
    public static final double CARRY = 0.95;

    private static final int RED_SCORING = 30, RED_AUDIENCE = 34, BLUE_AUDIENCE = 38, BLUE_SCORING = 42;

    /** One camera reading of one tag, camera space, metres. */
    public static class Tag {
        public final int id;
        public final double right, down, forward;

        public Tag(int id, double right, double down, double forward) {
            this.id = id;
            this.right = right;
            this.down = down;
            this.forward = forward;
        }
    }

    /** Everything needed to aim, from where the robot is now. */
    public static class Aim {
        /** Turret axis to the point under the middle of the opening, metres. */
        public double distance;
        /** The distance to SHOOT for: the same when standing still, different while the robot drives toward or away. */
        public double shotDistance;
        /** How far the aim point is moved to cancel the robot's own motion, metres. */
        public double lead;
        /** Direction to shoot in: odometry frame, and relative to the robot's front (what the turret needs), degrees. */
        public double fieldDeg, turretDeg;
        /** 0 = straight into the opening, 90 = along it, more = we are behind it. */
        public double approachDeg;
        /** Robot centre measured from the HIVE's pivot: out = away from it on the side of the CELL that is up, across = left of that. */
        public double robotOut, robotAcross;
    }

    private static class Pose {
        final double t, x, y, heading, turretDeg;

        Pose(double t, double x, double y, double heading, double turretDeg) {
            this.t = t;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.turretDeg = turretDeg;
        }
    }

    private final ArrayDeque<Pose> history = new ArrayDeque<>();
    /** Frame counts for the log: [0] with our tags, [1] used, [2] wrong height, [3] jumped, [4] no direction yet, [5] too old. */
    public final int[] stats = new int[6];
    private boolean red = true;
    /** Alliance not chosen yet: the first of our tags seen picks it (red 30 - 37, blue 38 - 45). */
    private boolean allianceDecided = false;
    private String allianceSource = "not decided yet: waiting for tags";

    private double pivotX, pivotY, yaw;       // yaw: direction the SCORING (away from the audience) CELL points
    private int pivotCount = 0;
    private double yawWeight = 0.0;
    private int yawFrames = 0;
    private int pivotRejects = 0, yawRejects = 0;
    private boolean tipKnown = false, scoringUp = false;
    private int tipVotes = 0;
    private double lastSeen = Double.NEGATIVE_INFINITY;
    private double lastVisible = Double.NEGATIVE_INFINITY;
    private double lastHeight = Double.NaN;
    private String lastIds = "";

    public void setAlliance(boolean isRed) {
        if (isRed != red) {
            red = isRed;
            reset();
        }
    }

    /** The driver chose (X / B): no auto-pick. */
    public void pickAlliance(boolean isRed) {
        setAlliance(isRed);
        allianceDecided = true;
        allianceSource = "picked";
    }

    public boolean isAllianceDecided() {
        return allianceDecided;
    }

    public String allianceSource() {
        return allianceSource;
    }

    public boolean isRed() {
        return red;
    }

    /**
     * Forget where the HIVE is, but keep the robot's pose history and the alliance: used when the tags should be in
     * view and have not been seen for a long time, so a wrong estimate (odometry slip, a bad frame) is not followed
     * for ever. The turret then searches again and starts from fresh camera frames.
     */
    public void forgetHive() {
        pivotCount = 0;
        yawWeight = 0.0;
        yawFrames = 0;
        pivotRejects = yawRejects = 0;
        tipKnown = false;
        tipVotes = 0;
        lastSeen = Double.NEGATIVE_INFINITY;
    }

    public double getYaw() {
        return yaw;
    }

    public boolean isScoringUp() {
        return scoringUp;
    }

    /**
     * Start from a HIVE estimate saved earlier (the end of AUTO), in the same odometry frame. Counts as known, so the
     * turret can point at it straight away; it is only weighted lightly, so the first camera frames correct it, and if
     * it is far out (over JUMP_M) the usual rejects throw it away and the camera starts again.
     */
    public void seed(double px, double py, double yawRad, boolean scoringUpNow) {
        pivotX = px;
        pivotY = py;
        yaw = wrap(yawRad);
        scoringUp = scoringUpNow;
        pivotCount = FRAMES_TO_AIM;
        yawFrames = DIRECTION_FRAMES_TO_AIM;
        yawWeight = 2.0;
        pivotRejects = yawRejects = 0;
        tipKnown = true;
        tipVotes = 0;
    }

    /** Forget the HIVE (call if the odometry is reset). */
    public void reset() {
        lastCheckT = Double.NaN;
        history.clear();
        pivotCount = 0;
        yawWeight = 0.0;
        yawFrames = 0;
        pivotRejects = yawRejects = 0;
        tipKnown = false;
        tipVotes = 0;
        lastSeen = lastVisible = Double.NEGATIVE_INFINITY;
        lastHeight = Double.NaN;
        lastIds = "";
    }

    /** Every loop: where the robot and turret are now (seconds, metres, radians, turret degrees). */
    public void addPose(double t, double x, double y, double heading, double turretDeg) {
        history.addLast(new Pose(t, x, y, heading, turretDeg));
        while (!history.isEmpty() && history.peekFirst().t < t - HISTORY_S) {
            history.removeFirst();
        }
    }

    /** A camera frame taken at time t (already corrected for the camera's latency). True if it was used. */
    public boolean addFrame(double t, List<Tag> tags) {
        noteVisible(t, tags);
        boolean ours = false;
        int base1 = red ? RED_SCORING : BLUE_SCORING, base2 = red ? RED_AUDIENCE : BLUE_AUDIENCE;
        for (Tag tag : tags) ours |= (tag.id >= base1 && tag.id < base1 + 4) || (tag.id >= base2 && tag.id < base2 + 4);
        if (ours) stats[0]++;
        Pose p = poseAt(t);
        if (p == null) {
            if (ours) stats[5]++;
            return false;
        }
        boolean a = addCluster(t, p, tags, base1, true);
        boolean b = addCluster(t, p, tags, base2, false);
        if (a || b) stats[1]++;
        return a || b;
    }

    /** Known well enough to aim: pivot, direction and which CELL is up. */
    /** The HIVE pivot, odometry frame (metres). Only meaningful when isKnown(). */
    public double getPivotX() {
        return pivotX;
    }

    public double getPivotY() {
        return pivotY;
    }

    public boolean isKnown() {
        return pivotCount >= FRAMES_TO_AIM && yawFrames >= DIRECTION_FRAMES_TO_AIM && tipKnown;
    }

    /** Seconds since one of our tags was last used. */
    public double age(double now) {
        return now - lastSeen;
    }

    /** Height of the last cluster seen: should read about 1.27 (up) or 0.91 (down). If not, the camera pitch or height is off. */
    public double lastTagHeight() {
        return lastHeight;
    }

    public String lastTagIds() {
        return lastIds;
    }

    public String upCell() {
        return !tipKnown ? "?" : scoringUp ? "SCORING side" : "AUDIENCE side";
    }

    /** Motion over the last VELOCITY_WINDOW_S: {x, y of the TURRET AXIS in m/s, turning in rad/s}, odometry frame. */
    public double[] velocity() {
        Pose now = history.peekLast(), then = null;
        for (Iterator<Pose> it = history.descendingIterator(); it.hasNext(); ) {
            Pose p = it.next();
            if (p != now) then = p;
            if (now.t - p.t >= VELOCITY_WINDOW_S) break;
        }
        if (then == null || now.t - then.t < 0.005) {
            return new double[]{0.0, 0.0, 0.0};
        }
        double dt = now.t - then.t;
        return new double[]{
                (now.x - then.x + TURRET_FORWARD_M * (Math.cos(now.heading) - Math.cos(then.heading))) / dt,
                (now.y - then.y + TURRET_FORWARD_M * (Math.sin(now.heading) - Math.sin(then.heading))) / dt,
                wrap(now.heading - then.heading) / dt};
    }

    /**
     * Aim from a robot pose, or null if the HIVE is not known yet.
     *
     * The ball keeps the robot's speed when it leaves, so while the robot drives it lands beside the target by
     * (robot speed x time in the air). Shooting at a point moved the OTHER way by that much cancels it. The time in
     * the air depends on the distance, so it is worked out a few times over until it settles.
     *
     * @param v from velocity() (zeros = standing still)
     */
    public Aim aim(double x, double y, double heading, double[] v, ShotModel model) {
        if (!isKnown()) {
            return null;
        }
        double sign = scoringUp ? 1.0 : -1.0;
        double ox = sign * Math.cos(yaw), oy = sign * Math.sin(yaw);     // the way the CELL that is up points
        double tx = x + TURRET_FORWARD_M * Math.cos(heading), ty = y + TURRET_FORWARD_M * Math.sin(heading);
        double dx = pivotX + ox * OPENING_OUT_M - tx, dy = pivotY + oy * OPENING_OUT_M - ty;
        Aim a = new Aim();
        a.distance = Math.hypot(dx, dy);
        a.approachDeg = Math.toDegrees(Math.abs(wrap(Math.atan2(dy, dx) - Math.atan2(-oy, -ox))));
        double sx = dx, sy = dy;
        for (int i = 0; i < 8; i++) {
            double air = model.flightTime(Math.hypot(sx, sy)) * CARRY;
            sx = dx - v[0] * air;
            sy = dy - v[1] * air;
        }
        a.shotDistance = Math.hypot(sx, sy);
        a.lead = Math.hypot(sx - dx, sy - dy);
        double dir = Math.atan2(sy, sx);
        a.fieldDeg = Math.toDegrees(dir);
        a.turretDeg = Math.toDegrees(wrap(dir - heading));
        double rx = x - pivotX, ry = y - pivotY;
        a.robotOut = rx * ox + ry * oy;
        a.robotAcross = -rx * oy + ry * ox;
        return a;
    }

    /** Seconds since any of our tags was in view at all, even in a frame that was not used (for spinning the flywheel up). */
    public double visibleAge(double now) {
        return now - lastVisible;
    }

    /**
     * Should the camera be seeing the tags of the CELL that is up (if it still is up)? When this is true but no tags
     * come in, the HIVE has probably tipped: the lowered tags drop out of the bottom of the picture at longer range,
     * and the odometry alone would go on aiming at a CELL that is no longer up.
     */
    public boolean tagsExpected(double x, double y, double heading, double turretDeg) {
        if (!isKnown()) {
            return false;
        }
        double sign = scoringUp ? 1.0 : -1.0;
        double g = heading + Math.toRadians(turretDeg);
        double dx = pivotX + sign * Math.cos(yaw) * TAG_UP_OUT - x - TURRET_FORWARD_M * Math.cos(heading) - CAMERA_FORWARD_M * Math.cos(g);
        double dy = pivotY + sign * Math.sin(yaw) * TAG_UP_OUT - y - TURRET_FORWARD_M * Math.sin(heading) - CAMERA_FORWARD_M * Math.sin(g);
        double dz = TAG_UP_HEIGHT_M - CAMERA_HEIGHT_M;
        double ahead = dx * Math.cos(g) + dy * Math.sin(g), left = -dx * Math.sin(g) + dy * Math.cos(g);
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = ahead * Math.cos(pitch) + dz * Math.sin(pitch), up = -ahead * Math.sin(pitch) + dz * Math.cos(pitch);
        return forward > 0.2 && Math.abs(Math.toDegrees(Math.atan2(up, forward))) < SURE_VIEW_V_DEG
                && Math.abs(Math.toDegrees(Math.atan2(left, forward))) < SURE_VIEW_H_DEG;
    }

    /** Note that our tags are in view without using the frame for aiming. */
    public void noteVisible(double t, List<Tag> tags) {
        if (!allianceDecided) {
            int redTags = 0, blueTags = 0;
            StringBuilder ids = new StringBuilder();
            for (Tag tag : tags) {
                if (tag.id >= RED_SCORING && tag.id < RED_SCORING + 8) { redTags++; ids.append(tag.id).append(' '); }
                if (tag.id >= BLUE_AUDIENCE && tag.id < BLUE_AUDIENCE + 8) { blueTags++; ids.append(tag.id).append(' '); }
            }
            if (redTags + blueTags > 0) {
                setAlliance(redTags >= blueTags);
                allianceDecided = true;
                allianceSource = "auto, from tags " + ids.toString().trim();
            }
        }
        int base1 = red ? RED_SCORING : BLUE_SCORING, base2 = red ? RED_AUDIENCE : BLUE_AUDIENCE;
        for (Tag tag : tags) {
            if ((tag.id >= base1 && tag.id < base1 + 4) || (tag.id >= base2 && tag.id < base2 + 4)) {
                lastVisible = t;
            }
        }
    }

    // ----------------------------------------------------------------------------------------------------

    private boolean addCluster(double t, Pose p, List<Tag> tags, int base, boolean scoring) {
        double[][] at = new double[4][];
        double height = 0.0;
        int n = 0;
        StringBuilder ids = new StringBuilder();
        for (Tag tag : tags) {
            int i = tag.id - base;
            if (i < 0 || i > 3 || tag.forward < 0.1) continue;
            if (tag.right * tag.right + tag.down * tag.down + tag.forward * tag.forward > MAX_TAG_RANGE_M * MAX_TAG_RANGE_M) continue;
            at[i] = toField(p, tag);
            height += at[i][2];
            n++;
            ids.append(tag.id).append(' ');
        }
        if (n == 0) {
            return false;
        }
        height /= n;
        lastHeight = height;
        lastIds = ids.toString().trim();
        boolean up = height > UP_MIN_M && height < UP_MAX_M;
        boolean down = height > DOWN_MIN_M && height < DOWN_MAX_M;
        if (!up && !down) {
            stats[2]++;
            return false;
        }

        // ---- direction, from the two tags furthest apart ----
        int first = -1, last = -1;
        for (int i = 0; i < 4; i++) {
            if (at[i] != null) {
                if (first < 0) first = i;
                last = i;
            }
        }
        double span = TAG_X[last] - TAG_X[first];
        if (last > first) {
            double lx = at[last][0] - at[first][0], ly = at[last][1] - at[first][1];
            if (Math.abs(Math.hypot(lx, ly) - span) < 0.2 * span) {
                // tag numbers rise along the cluster; turning that a quarter turn clockwise points out of the CELL
                double out = Math.atan2(-lx, ly);
                updateYaw(scoring ? out : out + Math.PI, span / (TAG_X[3] - TAG_X[0]));
            }
        }
        if (yawWeight <= 0.0) {
            stats[4]++;
            return false;
        }

        // ---- pivot, from every tag seen ----
        double sign = scoring ? 1.0 : -1.0;
        double ox = sign * Math.cos(yaw), oy = sign * Math.sin(yaw);
        double out = up ? TAG_UP_OUT : TAG_DOWN_OUT;
        double px = 0.0, py = 0.0;
        for (int i = 0; i < 4; i++) {
            if (at[i] != null) {
                px += (at[i][0] + oy * TAG_X[i] - ox * out) / n;
                py += (at[i][1] - ox * TAG_X[i] - oy * out) / n;
            }
        }
        checkOdometry(t, p, px, py);
        if (!updatePivot(px, py)) {
            stats[3]++;
            return false;
        }

        // ---- which CELL is up ----
        boolean seesScoringUp = scoring == up;
        if (!tipKnown || seesScoringUp != scoringUp) {
            if (++tipVotes >= FRAMES_TO_TIP) {
                tipKnown = true;
                scoringUp = seesScoringUp;
                tipVotes = 0;
            }
        } else {
            tipVotes = 0;
        }
        lastSeen = t;
        return true;
    }

    // ---- odometry check ----
    // The HIVE's pivot does not move. If the odometry is right, the pivot worked out from two frames a moment apart is
    // the same however the robot drove in between. If a pod counts BACKWARDS, it shifts by about twice the distance the
    // odometry says the robot drove along that pod's direction (k = +2); if it counts half as far, k = -1. k near 0 = OK.
    private double lastCheckT = Double.NaN, lastCheckX, lastCheckY, lastCheckPx, lastCheckPy;
    private final double[] checkMD = new double[2], checkDD = new double[2];   // [0] forward pod, [1] sideways pod

    private void checkOdometry(double t, Pose p, double px, double py) {
        if (!Double.isNaN(lastCheckT) && t - lastCheckT > 0.0 && t - lastCheckT < 0.3) {
            double dx = p.x - lastCheckX, dy = p.y - lastCheckY, mx = px - lastCheckPx, my = py - lastCheckPy;
            double c = Math.cos(p.heading), s = Math.sin(p.heading);
            double[] d = {dx * c + dy * s, -dx * s + dy * c}, m = {mx * c + my * s, -mx * s + my * c};
            for (int i = 0; i < 2; i++) {
                if (Math.abs(m[i]) < 0.25) {     // a wild frame says nothing
                    checkMD[i] += m[i] * d[i];
                    checkDD[i] += d[i] * d[i];
                }
            }
        }
        lastCheckT = t;
        lastCheckX = p.x;
        lastCheckY = p.y;
        lastCheckPx = px;
        lastCheckPy = py;
    }

    /** For the screen and log: whether the odometry looks right, once the robot has driven while seeing tags. */
    public String odometryCheck() {
        String[] names = {"forward", "sideways"};
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < 2; i++) {
            if (checkDD[i] < 0.015) {
                sb.append(names[i]).append(" ? (drive it while the tags are seen)  ");
                continue;
            }
            double k = checkMD[i] / checkDD[i];
            sb.append(String.format(java.util.Locale.US, "%s %s (k %+.1f)  ", names[i],
                    k > 1.0 ? "LOOKS REVERSED" : k < -0.6 ? "COUNTS TOO LITTLE" : Math.abs(k) < 0.4 ? "ok" : "unsure", k));
        }
        return sb.toString().trim();
    }

    private void updateYaw(double measured, double weight) {
        double error = wrap(measured - yaw);
        if (yawWeight <= 0.0) {
            yaw = wrap(measured);
            yawWeight = weight;
            yawFrames = 1;
            return;
        }
        if (yawWeight > 3.0 && Math.abs(error) > Math.toRadians(JUMP_DEG)) {
            if (++yawRejects >= REJECTS_TO_RESET) {
                yawWeight = 0.0;
                yawFrames = 0;
                pivotCount = 0;
                yawRejects = 0;
            }
            return;
        }
        yawRejects = 0;
        yawFrames++;
        double w2 = weight * weight;           // a short baseline is a much noisier direction
        yawWeight += w2;
        yaw = wrap(yaw + error * Math.max(w2 / yawWeight, YAW_GAIN * w2));
    }

    private boolean updatePivot(double x, double y) {
        if (pivotCount == 0) {
            pivotX = x;
            pivotY = y;
            pivotCount = 1;
            return true;
        }
        if (Math.hypot(x - pivotX, y - pivotY) > JUMP_M) {
            if (++pivotRejects >= REJECTS_TO_RESET) {
                pivotCount = 0;                // the odometry must have slipped: start again from the camera
                pivotRejects = 0;
            }
            return false;
        }
        pivotRejects = 0;
        pivotCount++;
        double gain = Math.max(1.0 / pivotCount, PIVOT_GAIN);
        pivotX += gain * (x - pivotX);
        pivotY += gain * (y - pivotY);
        return true;
    }

    /** A tag in the odometry frame: x, y, and height above the tiles. */
    private static double[] toField(Pose p, Tag tag) {
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double ahead = tag.forward * Math.cos(pitch) + tag.down * Math.sin(pitch) + CAMERA_FORWARD_M;
        double left = -tag.right;
        double height = CAMERA_HEIGHT_M + tag.forward * Math.sin(pitch) - tag.down * Math.cos(pitch);
        double a = p.heading + Math.toRadians(p.turretDeg);
        return new double[]{
                p.x + TURRET_FORWARD_M * Math.cos(p.heading) + ahead * Math.cos(a) - left * Math.sin(a),
                p.y + TURRET_FORWARD_M * Math.sin(p.heading) + ahead * Math.sin(a) + left * Math.cos(a),
                height};
    }

    /** The robot's pose at an earlier moment, between the two nearest stored ones. */
    private Pose poseAt(double t) {
        if (history.isEmpty() || t < history.peekFirst().t - 0.02 || t > history.peekLast().t + 0.05) {
            return null;
        }
        Pose before = null;
        for (Iterator<Pose> it = history.descendingIterator(); it.hasNext(); ) {
            Pose p = it.next();
            if (p.t <= t) {
                if (before == null) return p;
                double f = (t - p.t) / Math.max(before.t - p.t, 1e-6);
                return new Pose(t, p.x + f * (before.x - p.x), p.y + f * (before.y - p.y),
                        p.heading + f * wrap(before.heading - p.heading), p.turretDeg + f * (before.turretDeg - p.turretDeg));
            }
            before = p;
        }
        return before;
    }

    static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public String toString() {
        return String.format(java.util.Locale.US, "pivot %.2f %.2f  yaw %.0f  up %s  %s", pivotX, pivotY,
                Math.toDegrees(yaw), upCell(), Arrays.toString(new int[]{pivotCount, pivotRejects, yawRejects}));
    }
}
