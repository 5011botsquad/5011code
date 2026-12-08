package org.firstinspires.ftc.teamcode;

/**
 * AUTO -> TELEOP: where the robot ended the autonomous, and where the HIVE was, so the TeleOp starts knowing both
 * instead of from zero.
 *
 * Everything is in the AUTO's odometry frame (zero = where the robot stood at the auto's INIT). The TeleOp puts its
 * odometry back to the saved pose, so it carries on in that same frame, and the HIVE estimate is valid as it is. The
 * camera keeps correcting it as soon as tags are seen.
 *
 * Saved on the hub (auto_end.txt) when the auto stops. Used once, only by the same alliance, and only within
 * MAX_AGE_S: a practice TeleOp started later, or after the robot was carried somewhere else, starts from zero.
 */
public final class AutoHandoff {

    /** Older than this = not from the match that just happened: not used. */
    public static final double MAX_AGE_S = 180.0;
    private static final String FILE = "auto_end.txt";

    private AutoHandoff() {
    }

    /** What the auto left: robot pose (odometry frame, metres / radians) and the HIVE, if it was known. */
    public static class State {
        public double x, y, heading, turretDeg, ageS;
        public boolean hiveKnown, scoringUp;
        public double pivotX, pivotY, yaw;
    }

    private static double nowS() {
        return System.currentTimeMillis() / 1000.0;
    }

    /** Call when the auto stops. */
    public static void save(Robot robot, boolean red) {
        Robot.SavedNumbers s = new Robot.SavedNumbers(FILE);
        HiveTracker hive = robot.autoAim.hive;
        s.put("time_s", nowS());
        s.put("red", red ? 1.0 : 0.0);
        s.put("x", robot.odometry.getX());
        s.put("y", robot.odometry.getY());
        s.put("heading", robot.odometry.getHeadingRadians());
        s.put("turret_deg", robot.turret.getAngleDeg());
        s.put("hive_known", hive.isKnown() ? 1.0 : 0.0);
        s.put("pivot_x", hive.getPivotX());
        s.put("pivot_y", hive.getPivotY());
        s.put("yaw", hive.getYaw());
        s.put("scoring_up", hive.isScoringUp() ? 1.0 : 0.0);
        s.put("used", 0.0);
        s.save();
    }

    /** The auto's end, or null if there is none to use (none saved, too old, already used, other alliance). */
    public static State load(boolean red) {
        Robot.SavedNumbers s = new Robot.SavedNumbers(FILE);
        if (!s.has("time_s") || s.get("used", 1.0) > 0.5 || (s.get("red", -1.0) > 0.5) != red) {
            return null;
        }
        double age = nowS() - s.get("time_s", 0.0);
        if (age < 0.0 || age > MAX_AGE_S) {
            return null;
        }
        State st = new State();
        st.ageS = age;
        st.x = s.get("x", 0.0);
        st.y = s.get("y", 0.0);
        st.heading = s.get("heading", 0.0);
        st.turretDeg = s.get("turret_deg", 0.0);
        st.hiveKnown = s.get("hive_known", 0.0) > 0.5;
        st.pivotX = s.get("pivot_x", 0.0);
        st.pivotY = s.get("pivot_y", 0.0);
        st.yaw = s.get("yaw", 0.0);
        st.scoringUp = s.get("scoring_up", 0.0) > 0.5;
        if (Double.isNaN(st.x) || Double.isNaN(st.y) || Double.isNaN(st.heading)) {
            return null;
        }
        return st;
    }

    /** Once picked up, it is not used again (a TeleOp restarted later would be somewhere else). */
    public static void markUsed() {
        Robot.SavedNumbers s = new Robot.SavedNumbers(FILE);
        s.put("used", 1.0);
        s.save();
    }
}
