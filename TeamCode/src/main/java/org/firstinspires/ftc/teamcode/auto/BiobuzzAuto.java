package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.AutoHandoff;
import org.firstinspires.ftc.teamcode.AutoPlanner;
import org.firstinspires.ftc.teamcode.HiveTracker;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.ShotPresets;

/**
 * The BIOBUZZ autonomous (30 s). "Shoot + Park" shoots the 4 pre-loaded balls at our HIVE, then parks; "Park Only"
 * just parks. PARK = partly in our LOADING ZONE at the end of AUTO: 5 points, plus 3 for LEAVE (off the wall). It
 * parks with only ONE CORNER in the zone, leaving the rest for our partner.
 *
 * RED / BLUE and START 1 / START 2 are separate OpModes: nothing to set at the start. Where to put the robot is on the
 * Driver Station screen during INIT, and in AutoPlanner:
 *   START 1 (RED): tile C1 on the AUDIENCE wall (3rd tile from the red wall, right in front of the red HIVE), back
 *                  flat on the wall, facing away from the audience. The backboard shot: shoots from there.
 *   START 2 (RED): tile A4 on the RED wall (the tile next to the LOADING ZONE tile, audience side of it), back flat
 *                  on the wall, facing the blue wall. Drives to the backboard spot to shoot.
 *   BLUE: the same turned round: START 1 = tile D6 on the far wall, START 2 = tile F3 on the blue wall.
 *   Always: centred on the tile (same gap from each side of the robot to the tile seams), sides parallel to the
 *   seams, turret STRAIGHT AHEAD, 4 balls in, robot still at INIT (the odometry and the turret zero then).
 *
 * The ramp goes UP at INIT and stays up. The turret tracks the HIVE the whole time; every good camera frame says
 * where the HIVE pivot is, and the pivot does not move, so that corrects the robot's position (a start a few inches
 * off, wheel slip). Before the end the turret goes back to straight ahead, ready for TeleOp.
 */
public abstract class BiobuzzAuto extends OpMode {

    /** Stop shooting by this time at the latest, so there is time to park. */
    public static final double SHOOT_UNTIL_S = 18.0;
    public static final int BALLS = 4;
    /** A ball went and then none for this long: out of balls, go and park. */
    public static final double OUT_OF_BALLS_S = 3.0;
    /** After 4 balls are counted, keep feeding this long: the count can be early, and the last ball must go OUT THE TOP. */
    public static final double FINISH_S = 1.2;
    /** Stop driving and turn the turret straight ahead by this time (AUTO ends at 30 s). */
    public static final double PARK_BY_S = 27.0;
    public static final double SIGHT_TIMEOUT_S = 0.8;
    /** The shot: the most consistent one, from the backboard spot (2026-12-05). Fixed, whatever the shot table says. */
    public static final double SHOT_RPM = 3000.0, SHOT_HOOD_DEG = 15.0;

    private enum Step { TO_SHOT, SHOOT, PARK, DONE }

    private Robot robot;
    private AutoPlanner plan;
    private final ShotPresets shots = new ShotPresets();
    private final ElapsedTime clock = new ElapsedTime();
    private Step step = Step.PARK;
    private int ballsAtStart = 0, lastBalls = 0;
    private double lastBallT = 0.0, allCountedT = Double.NaN;

    /** True: shoot the pre-loads first. */
    protected abstract boolean shoots();

    /** RED or BLUE. */
    protected abstract boolean red();

    /** START 2 (alliance wall) instead of START 1 (audience / far wall). */
    protected abstract boolean start2();

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        robot.autoAim.sightTimeoutS = SIGHT_TIMEOUT_S;
        robot.autoAim.setEnabled(true);
        robot.autoAim.setAlliance(red());
        robot.shooter.setContinuous(true);
        robot.shooter.useStandardFeed();     // 0.05 s burst, 0.12 s gap, whatever was last tuned
        robot.flowerRamp.up();               // ramp UP for the start (and held there)
    }

    @Override
    public void init_loop() {
        robot.readSensors();
        boolean red = red(), s2 = start2();
        telemetry.addLine("AUTO " + (red ? "RED" : "BLUE") + "  START " + (s2 ? 2 : 1) + "  " + (shoots() ? "SHOOT 4 + PARK" : "PARK ONLY"));
        telemetry.addLine("PUT THE ROBOT:");
        if (!s2) {
            telemetry.addLine(red ? "  1. tile C1: on the AUDIENCE wall, 3rd tile from the RED wall (right in front of the red HIVE)"
                    : "  1. tile D6: on the FAR wall (opposite the audience), 3rd tile from the BLUE wall (right in front of the blue HIVE)");
            telemetry.addLine(red ? "  2. back of the robot FLAT on the audience wall (both back corners touching)"
                    : "  2. back of the robot FLAT on the far wall (both back corners touching)");
            telemetry.addLine(red ? "  3. facing AWAY from the audience" : "  3. facing the audience");
        } else {
            telemetry.addLine(red ? "  1. tile A4: on the RED wall, 4th tile from the audience (next to the loading zone tile A5)"
                    : "  1. tile F3: on the BLUE wall, 3rd tile from the audience (next to the loading zone tile F2)");
            telemetry.addLine(red ? "  2. back of the robot FLAT on the red wall (both back corners touching)"
                    : "  2. back of the robot FLAT on the blue wall (both back corners touching)");
            telemetry.addLine(red ? "  3. facing the BLUE wall" : "  3. facing the RED wall");
        }
        telemetry.addLine("  4. centred on the tile: SAME gap from each side of the robot to the tile seams; sides parallel to the seams");
        telemetry.addLine("  5. turret STRAIGHT AHEAD, ramp UP, 4 balls in, then keep the robot STILL");
        telemetry.addLine("Parks with one corner in the " + (red ? "RED (tile A5)" : "BLUE (tile F2)") + " LOADING ZONE.");
        robot.autoAim.addTelemetry(telemetry);
        robot.odometry.addTelemetry(telemetry);
    }

    @Override
    public void start() {
        clock.reset();
        plan = new AutoPlanner(red(), start2());
        robot.shooter.start();
        robot.turret.setTargetDeg(0.0);
        robot.turret.enable();
        robot.flowerRamp.up();               // ramp stays UP
        if (shoots()) {
            double[][] toShot = plan.shotRoute();
            plan.setRoute(toShot);
            step = toShot.length > 0 ? Step.TO_SHOT : Step.SHOOT;
        } else {
            plan.setRoute(plan.parkRoute(false));
            step = Step.PARK;
        }
        ballsAtStart = robot.flywheel.getBallCount();
        lastBalls = 0;
        lastBallT = 0.0;
        allCountedT = Double.NaN;
    }

    @Override
    public void loop() {
        double t = clock.seconds();
        robot.readSensors();

        // where the robot really is: the HIVE pivot (from the tags) corrects the odometry
        HiveTracker hive = robot.autoAim.hive;
        if (hive.isKnown()) plan.updateFix(hive.getPivotX(), hive.getPivotY());

        // turret: tracks the HIVE (and searches for it) until the end, then straight ahead for TeleOp
        boolean centre = step == Step.DONE || t > PARK_BY_S;
        robot.autoAim.setEnabled(!centre);
        robot.autoAim.update();
        if (centre) {
            robot.turret.setTargetSpeed(0.0);
            robot.turret.setTargetDeg(0.0);
        }

        double ox = robot.odometry.getX(), oy = robot.odometry.getY(), oh = robot.odometry.getHeadingRadians();
        switch (step) {
            case TO_SHOT: {
                // spin the flywheel up on the way (no feeding until there and ready)
                robot.shooter.setAim(true, false, robot.autoAim.seesTag(), false);
                robot.shooter.update(SHOT_RPM, SHOT_HOOD_DEG, 0.0, 0.0, false);
                if (driveRoute(t, ox, oy, oh) || t > SHOOT_UNTIL_S) step = Step.SHOOT;
                break;
            }
            case SHOOT: {
                robot.drivetrain.driveRaw(0.0, 0.0, 0.0);
                int balls = robot.flywheel.getBallCount() - ballsAtStart;
                if (balls != lastBalls) {
                    lastBalls = balls;
                    lastBallT = t;
                }
                boolean ready = robot.autoAim.isReady();
                robot.shooter.setAim(true, ready, robot.autoAim.seesTag() || ready, false);
                robot.shooter.update(SHOT_RPM, SHOT_HOOD_DEG, 1.0, 0.0, false);
                if (balls >= BALLS && Double.isNaN(allCountedT)) allCountedT = t;
                boolean finished = !Double.isNaN(allCountedT) && t - allCountedT > FINISH_S;
                if (finished || (balls > 0 && t - lastBallT > OUT_OF_BALLS_S) || t > SHOOT_UNTIL_S) {
                    robot.shooter.stop();
                    plan.setRoute(plan.parkRoute(true));
                    step = Step.PARK;
                }
                break;
            }
            case PARK: {
                holdShooter();
                if (t > PARK_BY_S || driveRoute(t, ox, oy, oh)) {
                    robot.drivetrain.driveRaw(0.0, 0.0, 0.0);
                    step = Step.DONE;
                }
                break;
            }
            default:
                holdShooter();
                robot.drivetrain.driveRaw(0.0, 0.0, 0.0);
        }
        robot.update();

        double[] p = plan.fieldPose(ox, oy, oh);
        telemetry.addData("auto", "%s  %.1f s  %s start %d  balls shot %d", step, t, plan.isRed() ? "RED" : "BLUE",
                plan.isStart2() ? 2 : 1, lastBalls);
        telemetry.addData("position", "x %.0f in  y %.0f in  (tile %s)  heading %.0f deg  route point %d of %d",
                p[0] / AutoPlanner.IN, p[1] / AutoPlanner.IN, AutoPlanner.tile(p[0], p[1]), Math.toDegrees(p[2]),
                Math.min(plan.leg() + 1, plan.route().length), plan.route().length);
        telemetry.addData("tag fix", plan.isFixed() ? String.format(java.util.Locale.US, "%.1f in (odometry corrected by the HIVE)", plan.fixM() / AutoPlanner.IN)
                : "none yet (HIVE not seen): odometry only");
        robot.addTelemetry(telemetry);
    }

    /** One loop along the current route. True when it is at the end. Never drives without the odometry. */
    private boolean driveRoute(double t, double ox, double oy, double oh) {
        if (plan.isDone()) {
            robot.drivetrain.driveRaw(0.0, 0.0, 0.0);
            return true;
        }
        if (!robot.odometry.isReady()) {
            robot.drivetrain.driveRaw(0.0, 0.0, 0.0);
            return false;
        }
        double[] d = plan.drive(t, ox, oy, oh);
        robot.drivetrain.driveRaw(d[0], d[1], d[2]);
        return plan.isDone();
    }

    /**
     * Not shooting: indexer shut, flywheel off, intake and transfer STOPPED. Never "push down" in auto: that runs the
     * transfer backwards and the intake outwards, and spat the last ball out (2026-12-05).
     */
    private void holdShooter() {
        robot.shooter.setAim(true, false, false, false);
        robot.shooter.update(shots.rpm(), shots.hood(), 0.0, 0.0, false);
    }

    @Override
    public void stop() {
        if (robot != null) {
            if (plan != null) {
                AutoHandoff.save(robot, red());   // the TeleOp starts from here (robot pose + HIVE)
            }
            robot.stop();
        }
    }
}
