package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.AutoPlanner;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;

/**
 * CALIBRATION: makes the odometry right, so the autos drive where they should.
 *
 *   1. PUSH TEST (by hand): Y zeroes. Push the robot FORWARD one tile: x must read about +24 in. Push it LEFT one
 *      tile: y must read about +24 in. Turn it LEFT (counter-clockwise) a quarter turn: heading about +90.
 *      x goes the wrong way (minus)? press D-PAD UP. y goes the wrong way? press D-PAD LEFT. Saved on the hub at once,
 *      every OpMode uses it from then on; no code change.
 *   2. DRIVE CHECK: drive with the sticks. The screen says, for each pod, whether it counts the SAME way the robot is
 *      driven ("OK") or backwards ("REVERSED: press ..."). This is the exact problem that sent the auto into the wall.
 *   3. ROUTE TEST (A): drives a little route with the AUTO's own code: forward half a tile, LEFT one tile, then back
 *      right one tile. Needs 3 ft clear on the robot's left. It must end where it started the sideways move, give or
 *      take an inch or two. B or any stick stops it.
 */
@TeleOp(name = "Calibration (odometry + auto drive)", group = "BIOBUZZ")
public class Calibration extends OpMode {

    private static final double IN = AutoPlanner.IN;
    /** How much driving (power x metres) before the drive check gives a verdict. */
    private static final double CHECK_AFTER = 0.08;
    private static final double ROUTE_TIMEOUT_S = 10.0;

    private enum Mode { DRIVE, ZEROING, ROUTE }

    private Robot robot;
    private Mode mode = Mode.DRIVE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime modeTimer = new ElapsedTime();
    private AutoPlanner plan;
    private double lastX = 0.0, lastY = 0.0, lastH = 0.0;
    private double sumFwd = 0.0, sumLeft = 0.0, amountFwd = 0.0, amountLeft = 0.0;
    private double cmdFwd = 0.0, cmdLeft = 0.0;
    private String note = "";

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
    }

    @Override
    public void init_loop() {
        robot.readSensors();
        telemetry.addLine("CALIBRATION. Keep the robot STILL, then press START.");
        controls();
        robot.odometry.addTelemetry(telemetry);
    }

    @Override
    public void start() {
        GamepadUtil.clearPresses(gamepad1, gamepad2);
        clock.reset();
    }

    @Override
    public void loop() {
        robot.readSensors();
        double ox = robot.odometry.getX(), oy = robot.odometry.getY(), oh = robot.odometry.getHeadingRadians();

        // ---- buttons ----
        if (gamepad1.yWasPressed() && mode == Mode.DRIVE) {
            zero();
            note = "ZEROED (robot must be still)";
        }
        if (gamepad1.dpadUpWasPressed()) {
            robot.odometry.setReversed(!robot.odometry.isXReversed(), robot.odometry.isYReversed());
            resetCheck(0.0, 0.0, oh);
            note = "FORWARD pod flipped and SAVED: now " + (robot.odometry.isXReversed() ? "REVERSED" : "FORWARD") + ". Position zeroed.";
        }
        if (gamepad1.dpadLeftWasPressed()) {
            robot.odometry.setReversed(robot.odometry.isXReversed(), !robot.odometry.isYReversed());
            resetCheck(0.0, 0.0, oh);
            note = "SIDEWAYS pod flipped and SAVED: now " + (robot.odometry.isYReversed() ? "REVERSED" : "FORWARD") + ". Position zeroed.";
        }
        boolean sticks = Math.abs(gamepad1.left_stick_x) > 0.1 || Math.abs(gamepad1.left_stick_y) > 0.1 || Math.abs(gamepad1.right_stick_x) > 0.1;
        if (gamepad1.aWasPressed() && mode == Mode.DRIVE) {
            zero();
            mode = Mode.ZEROING;
            note = "ROUTE TEST: zeroing, keep still...";
        }
        if (mode != Mode.DRIVE && (gamepad1.bWasPressed() || sticks)) {
            mode = Mode.DRIVE;
            note = "ROUTE TEST STOPPED";
        }

        // ---- driving ----
        switch (mode) {
            case ZEROING:
                robot.drivetrain.driveRaw(0.0, 0.0, 0.0);
                cmdFwd = cmdLeft = 0.0;
                if (modeTimer.seconds() > 0.6 && robot.odometry.isReady()) {
                    // the auto's planner, pretending the robot is at RED start 1 (facing away from the audience)
                    plan = new AutoPlanner(true, false);
                    double sx = plan.startX() / IN, sy = plan.startY() / IN;
                    plan.setRoute(new double[][]{
                            {(sx) * IN, (sy + 12.0) * IN},             // forward half a tile
                            {(sx - 24.0) * IN, (sy + 12.0) * IN},      // LEFT one tile
                            {(sx) * IN, (sy + 12.0) * IN}});           // back right one tile
                    mode = Mode.ROUTE;
                    modeTimer.reset();
                    resetCheck(robot.odometry.getX(), robot.odometry.getY(), robot.odometry.getHeadingRadians());
                    note = "ROUTE TEST running: forward 12 in, LEFT 24 in, RIGHT 24 in (B stops)";
                }
                break;
            case ROUTE: {
                double[] d = plan.drive(clock.seconds(), ox, oy, oh);
                robot.drivetrain.driveRaw(d[0], d[1], d[2]);
                cmdFwd = d[0];
                cmdLeft = -d[1];
                if (plan.isDone() || modeTimer.seconds() > ROUTE_TIMEOUT_S) {
                    robot.drivetrain.driveRaw(0.0, 0.0, 0.0);
                    boolean timedOut = !plan.isDone();
                    double ex = ox / IN - 12.0, ey = oy / IN;   // should end 12 in forward, 0 in sideways
                    note = String.format(java.util.Locale.US, "ROUTE TEST %s: ended %.1f in %s / %.1f in %s of where it should (odometry). "
                                    + "Measure on the field too: the robot should be 12 in in front of where it started, not moved sideways.",
                            timedOut ? "TIMED OUT (it could not get there)" : "DONE",
                            Math.abs(ex), ex >= 0 ? "too far forward" : "short", Math.abs(ey), ey >= 0 ? "left" : "right");
                    mode = Mode.DRIVE;
                }
                break;
            }
            default: {
                double f = -gamepad1.left_stick_y, s = gamepad1.left_stick_x, r = gamepad1.right_stick_x;
                robot.drivetrain.driveRaw(f * 0.5, s * 0.5, r * 0.4);    // half speed, no heading hold: what you push is what it does
                cmdFwd = f;
                cmdLeft = -s;
            }
        }

        // ---- drive check: does each pod count the same way the robot is being driven? ----
        double dx = ox - lastX, dy = oy - lastY;
        double c = Math.cos(oh), sn = Math.sin(oh);
        double rf = c * dx + sn * dy, rl = -sn * dx + c * dy;      // the move, in the robot's own frame
        boolean turning = Math.abs(robot.odometry.getTurnRate()) > 0.6;
        if (!turning && mode != Mode.ZEROING) {
            if (Math.abs(cmdFwd) > 0.15) {
                sumFwd += Math.signum(cmdFwd) * rf;
                amountFwd += Math.abs(rf);
            }
            if (Math.abs(cmdLeft) > 0.15) {
                sumLeft += Math.signum(cmdLeft) * rl;
                amountLeft += Math.abs(rl);
            }
        }
        lastX = ox;
        lastY = oy;
        lastH = oh;
        robot.update();

        // ---- screen ----
        telemetry.addLine(mode == Mode.ROUTE ? ">>> ROUTE TEST RUNNING (B = stop) <<<" : ">>> CALIBRATION <<<");
        if (!note.isEmpty()) telemetry.addLine(note);
        telemetry.addLine("");
        telemetry.addLine("LIVE ODOMETRY (from the last zero):");
        telemetry.addData("  x (forward +)", "%+.1f in   %s", ox / IN, robot.odometry.isXReversed() ? "[forward pod set REVERSED]" : "[forward pod set FORWARD]");
        telemetry.addData("  y (left +)", "%+.1f in   %s", oy / IN, robot.odometry.isYReversed() ? "[sideways pod set REVERSED]" : "[sideways pod set FORWARD]");
        telemetry.addData("  heading (left +)", "%+.0f deg", Math.toDegrees(oh));
        telemetry.addData("  odometry", robot.odometry.isPresent() ? (robot.odometry.isReady() ? "READY" : "NOT READY (keep still)") : "NOT FOUND (\"odom\" in the config?)");
        telemetry.addLine("");
        telemetry.addLine("DRIVE CHECK (drive straight forward/back, then straight left/right):");
        telemetry.addData("  forward pod", verdict(sumFwd, amountFwd, "D-PAD UP"));
        telemetry.addData("  sideways pod", verdict(sumLeft, amountLeft, "D-PAD LEFT"));
        telemetry.addLine("");
        controls();
        telemetry.addData("gamepad 1 sticks", "L x %+.2f  L y %+.2f  R x %+.2f   (all 0 when you push them = gamepad not assigned: Start + A)",
                gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        robot.drivetrain.addTelemetry(telemetry);
        telemetry.addData("battery", "%.1f V%s", robot.getBatteryVolts(), robot.getBatteryVolts() < 9.0 ? "  NO BATTERY POWER: is the battery in and the switch ON?" : "");
    }

    private String verdict(double sum, double amount, String button) {
        if (amount < CHECK_AFTER) return "? (drive it that way a bit more)";
        double k = sum / amount;
        if (k > 0.6) return String.format(java.util.Locale.US, "OK (counts the right way, %.0f%%)", k * 100.0);
        if (k < -0.6) return "REVERSED: press " + button + " to flip it, then check again";
        return "UNSURE: drive straighter (no turning) and press Y to start the check again";
    }

    private void zero() {
        robot.odometry.zero();
        modeTimer.reset();
        resetCheck(0.0, 0.0, 0.0);
    }

    private void resetCheck(double x, double y, double h) {
        sumFwd = sumLeft = amountFwd = amountLeft = 0.0;
        lastX = x;
        lastY = y;
        lastH = h;
    }

    private void controls() {
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("Y ........... ZERO the position (robot still) + restart the drive check");
        telemetry.addLine("Push test ... push FORWARD 1 tile: x about +24.  push LEFT 1 tile: y about +24");
        telemetry.addLine("D-pad UP .... flip the FORWARD pod (saved)");
        telemetry.addLine("D-pad LEFT .. flip the SIDEWAYS pod (saved)");
        telemetry.addLine("L stick ..... drive / strafe (half speed)   R stick X ... turn");
        telemetry.addLine("A ........... ROUTE TEST with the auto's code: fwd 12 in, LEFT 24, RIGHT 24 (3 ft clear on the left!)");
        telemetry.addLine("B ........... stop the route test");
        telemetry.addLine("----------------");
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }
}
