package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.AutoHandoff;
import org.firstinspires.ftc.teamcode.HiveTracker;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;

import java.util.Locale;

/**
 * THE TELEOP ("BIOBUZZ TeleOp RED" / "BIOBUZZ TeleOp BLUE", gamepad 1): drive, shoot, and TUNE the automatic shot.
 * It STARTS IN MANUAL with TRACKING OFF (turret straight ahead): nothing shoots by itself until you press X for AUTO.
 * Tap B turns tracking (the turret following our HIVE) on and off; LT is the outtake (intake + transfer), D-pad LEFT
 * backs up the transfer only. Only OUR alliance's HIVE tags are ever used (red 30-37, blue 38-45).
 * Tracking OFF: shooting works without any tags (MANUAL, RB); AUTO needs tracking on.
 *
 *   X switches AUTO <-> MANUAL (it starts in MANUAL). With tracking on the turret follows the tags in both.
 *     MANUAL: you set the hood and the rpm, LB = flywheel, RB = shooting ON / OFF (it keeps feeding until RB again).
 *             When a shot goes in, press the RIGHT STICK to SAVE it (distance from the tags + hood + rpm): "Auto Shoot"
 *             and AUTO here use the saved shots, filling in between them. Save a few distances.
 *     AUTO:   it shoots by itself when the shot is ready, with the saved shots (or the calculation where there are none).
 *   The ramp only moves when you press A. All the buttons are listed on the Driver Station screen.
 */
public abstract class AutoShotTest extends OpMode {

    /** RED or BLUE: fixed by the OpMode picked ("BIOBUZZ TeleOp RED" / "BLUE"), nothing to set at the start. */
    protected abstract boolean red();

    public static final double SIGHT_TIMEOUT_S = 0.8;
    /** Manual hood speed while d-pad up / down is held, degrees per second. */
    public static final double HOOD_RATE = 6.0;
    public static final double RPM_STEP = 25.0;
    /** Starting manual shot: the same as the auto, the backboard shot (2026-12-05). */
    public static final double START_RPM = org.firstinspires.ftc.teamcode.auto.BiobuzzAuto.SHOT_RPM,
            START_HOOD = org.firstinspires.ftc.teamcode.auto.BiobuzzAuto.SHOT_HOOD_DEG;

    /**
     * AUTO mode (X): shoots by itself, with the same rpm / hood as MANUAL (3000 / 15 to start), only when the HIVE
     * opening is between these distances (the backboard shot is about 1.16 m: a bit nearer or further is fine, too close
     * is not), roughly in front of the open CELL, the tags are being seen and the turret is on target.
     */
    public static final double AUTO_MIN_M = 1.00, AUTO_MAX_M = 1.40, AUTO_MAX_APPROACH_DEG = 45.0;

    private Robot robot;
    private boolean handoffTried = false;
    private String handoffNote = "";
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean autoShoot = false;
    private boolean slow = false;
    private double manualRpm = START_RPM, manualHood = START_HOOD;
    private String note = "";
    private boolean bUsedWithY = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        robot.autoAim.sightTimeoutS = SIGHT_TIMEOUT_S;
        robot.autoAim.setEnabled(false);         // TRACKING STARTS OFF: tap B to turn it on (turret straight ahead until then)
        robot.autoAim.setAlliance(red());
        robot.shooter.setContinuous(true);
        robot.shooter.useStandardFeed();         // same as the auto: 0.05 s burst, 0.12 s gap (Y / B+Y still change it)
    }

    @Override
    public void init_loop() {
        robot.readSensors();
        pickUpAutoEnd();
        if (handoffTried && !handoffNote.startsWith("no") && gamepad1.backWasPressed()) {
            robot.odometry.zero();              // robot was moved since the auto: start from zero instead
            robot.autoAim.hive.reset();
            handoffNote = "not used (Back pressed): starting from zero";
        }
        telemetry.addData("START POSITION", handoffNote.isEmpty() ? "waiting for the odometry..." : handoffNote);
        telemetry.addLine("BIOBUZZ TELEOP " + (red() ? "RED" : "BLUE") + ". Turret STRAIGHT AHEAD now. Keep the robot still.");
        telemetry.addLine("Starts in MANUAL with TRACKING OFF (turret straight ahead): tap B to track. The ramp only moves with A.");
        addControls();
        robot.autoAim.addTelemetry(telemetry);
        robot.odometry.addTelemetry(telemetry);
    }

    @Override
    public void start() {
        loopTimer.reset();
        GamepadUtil.clearPresses(gamepad1, gamepad2);
        gamepad1.startWasPressed();
        robot.shooter.start();
        robot.turret.setTargetDeg(0.0);
        robot.turret.enable();
        robot.flowerRamp.hold();          // power the ramp where it was left, so it does not sink
    }

    @Override
    public void loop() {
        double seconds = loopTimer.seconds();
        loopTimer.reset();
        robot.readSensors();
        pickUpAutoEnd();

        if (gamepad1.xWasPressed()) {
            autoShoot = !autoShoot;
            if (autoShoot) robot.autoAim.setEnabled(true);           // AUTO needs tracking: X turns it on too
            if (robot.shooter.isShooting()) robot.shooter.cancel();   // switching mode stops a manual shot
            note = "";
        }
        // B tap: tracking (lock-on: the turret following the HIVE) on / off. Toggles when B is LET GO, and not if Y
        // was pressed while B was held (B + Y = burst time).
        if (gamepad1.bWasPressed()) bUsedWithY = false;
        if (gamepad1.b && gamepad1.y) bUsedWithY = true;
        if (gamepad1.bWasReleased() && !bUsedWithY) {
            robot.autoAim.setEnabled(!robot.autoAim.isEnabled());
            note = robot.autoAim.isEnabled() ? "TRACKING ON" : "TRACKING OFF: turret straight ahead";
        }
        if (gamepad1.leftStickButtonWasPressed()) slow = !slow;
        boolean flywheelPressed = gamepad1.leftBumperWasPressed(), shootPressed = gamepad1.rightBumperWasPressed();
        boolean rpmDown = gamepad1.backWasPressed(), rpmUp = gamepad1.startWasPressed();
        boolean savePressed = gamepad1.rightStickButtonWasPressed();
        boolean pushDown = gamepad1.left_trigger > 0.3;   // LT = OUTTAKE: intake out + transfer backwards (stops a shot)
        robot.shooter.setTransferOut(gamepad1.dpad_left && !pushDown);   // D-pad LEFT = TRANSFER ONLY backwards, intake off

        robot.driveHolding(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, slow);

        // ---- turret: TRACKING ON = follows our HIVE (searches for it until found); OFF = straight ahead ----
        robot.autoAim.update();
        boolean tracking = robot.autoAim.isTracking();
        HiveTracker.Aim aim = robot.autoAim.getAim();
        if (!robot.autoAim.isEnabled()) {
            robot.turret.setTargetSpeed(0.0);
            robot.turret.setTargetDeg(0.0);
        }

        // ---- shooting ----
        boolean autoOn = autoShoot && robot.autoAim.isEnabled();   // AUTO needs tracking; tracking off = MANUAL shooting, no tags needed
        String range = aim == null ? "HIVE not known yet"
                : aim.distance < AUTO_MIN_M ? String.format(Locale.US, "TOO CLOSE (%.2f m, needs %.2f+): back up", aim.distance, AUTO_MIN_M)
                : aim.distance > AUTO_MAX_M ? String.format(Locale.US, "TOO FAR (%.2f m, needs under %.2f): get closer", aim.distance, AUTO_MAX_M)
                : aim.approachDeg > AUTO_MAX_APPROACH_DEG ? String.format(Locale.US, "too far round the side (%.0f deg): get in front of the open CELL", aim.approachDeg)
                : "";
        boolean ready = autoOn && range.isEmpty() && robot.autoAim.isReady();
        double rpm, hood;
        if (autoOn) {
            // same settings as MANUAL (the auto's 3000 / 15 to start); fires only in range, tags seen, turret on target
            robot.shooter.setAim(true, ready, robot.autoAim.seesTag() || ready, false);
            rpm = manualRpm;
            hood = manualHood;
        } else {
            // the same check as the auto: while the turret is tracking, each ball only goes when the turret is ON TARGET
            // (tags fresh, robot not driving / turning fast) and the flywheel is back to speed. No tracking: wheel only.
            boolean gate = robot.autoAim.isTracking();
            robot.shooter.setAim(gate, gate && robot.autoAim.isReady(), false, false);
            if (rpmUp) manualRpm = Math.min(manualRpm + RPM_STEP, 5500.0);
            if (rpmDown) manualRpm = Math.max(manualRpm - RPM_STEP, 1000.0);
            double hoodStep = ((gamepad1.dpad_down ? 1.0 : 0.0) - (gamepad1.dpad_up ? 1.0 : 0.0)) * HOOD_RATE * seconds;
            manualHood = Range.clip(manualHood + hoodStep, Robot.Hood.MIN_DEG, Robot.Hood.MAX_DEG);   // locked inside the ends
            if (flywheelPressed) robot.shooter.toggleFlywheel();
            if (shootPressed) robot.shooter.toggleShooting();
            if (savePressed) {
                if (aim == null) {
                    note = "NOT SAVED: no tags tracked, the distance is unknown";
                } else if (aim.lead > 0.05) {
                    note = "NOT SAVED: stand still to save";
                } else if (robot.autoAim.saveShot(aim.distance, manualHood, manualRpm)) {
                    note = String.format(Locale.US, "SAVED: %.2f m -> %.0f rpm, hood %.1f deg", aim.distance, manualRpm, manualHood);
                } else {
                    note = String.format(Locale.US, "NOT SAVED: %.2f m is outside 0.45 .. 2.00 m", aim.distance);
                }
            }
            rpm = manualRpm;
            hood = manualHood;
        }
        robot.shooter.setContinuous(autoOn);      // MANUAL never fires by itself: only RB
        robot.shooter.update(rpm, hood, gamepad1.right_trigger, gamepad1.left_trigger, pushDown);

        // ---- ramp and burst time ----
        if (gamepad1.aWasPressed()) robot.flowerRamp.toggle();
        if (gamepad1.yWasPressed()) {
            if (gamepad1.b) robot.shooter.cycleBurstTime();   // B + Y: burst 0.01 s longer (1 ball per burst)
            else robot.shooter.cycleGapTime();                // Y: gap between bursts 0.005 s longer
        }

        robot.update();

        // ---- screen ----
        if (autoOn) {
            telemetry.addLine(">>> AUTO <<<  shoots by itself when in range + on target   (X = off)");
            telemetry.addLine(pushDown ? "LT HELD: outtake, not shooting" : ready ? "IN RANGE: SHOOTING"
                    : !range.isEmpty() ? range
                    : tracking ? "in range, waiting for the tags / turret on target / robot steady" : "looking for our HIVE's tags (searching)");
            telemetry.addData("AUTO SHOT", "%.0f rpm  hood %.1f deg  (same as manual)   distance %s   window %.2f .. %.2f m",
                    manualRpm, manualHood, aim == null ? "?" : String.format(Locale.US, "%.2f m", aim.distance), AUTO_MIN_M, AUTO_MAX_M);
        } else {
            telemetry.addLine(autoShoot ? ">>> MANUAL (AUTO picked, but TRACKING is OFF: tap B) <<<  RB shoots, no tags needed"
                    : ">>> MANUAL <<<  you set hood + rpm, RB shoots   (X = auto)");
            boolean waiting = robot.shooter.isShooting() && robot.autoAim.isTracking() && !robot.autoAim.isReady();
            telemetry.addData("MANUAL SHOT", "%.0f rpm  hood %.1f deg  shooting %s", manualRpm, manualHood,
                    !robot.shooter.isShooting() ? "off (RB = on)" : waiting ? "ON, WAITING for the turret to be on target (RB = off)" : "ON (RB = off)");
            telemetry.addData("distance", aim == null ? "unknown (no tags tracked)"
                    : String.format(Locale.US, "%.2f m  -> R stick click saves this shot for auto", aim.distance));
        }
        telemetry.addData("TRACKING", robot.autoAim.isEnabled() ? "ON (tap B = off)" : "OFF (tap B = on): turret straight ahead");
        if (!handoffNote.isEmpty()) telemetry.addData("start position", handoffNote);
        if (!note.isEmpty()) telemetry.addLine(note);
        telemetry.addData("burst", "%.2f s on (B+Y +0.01)   gap %.3f s (Y +0.005)", robot.shooter.getBurstTime(), robot.shooter.getGapTime());
        telemetry.addData("speed", slow ? "SLOW" : "full");
        addControls();
        robot.addTelemetry(telemetry);
    }

    /**
     * Once the odometry is ready after INIT: if the auto just ended (same alliance, under 3 min ago), carry on from
     * where it stopped: same position, and the HIVE where the auto last saw it, so the turret can point at it at once.
     */
    private void pickUpAutoEnd() {
        if (handoffTried || !robot.odometry.isReady()) return;
        handoffTried = true;
        AutoHandoff.State s = AutoHandoff.load(red());
        if (s == null) {
            handoffNote = "no auto just run: starting from zero (HIVE found from the tags)";
            return;
        }
        AutoHandoff.markUsed();
        robot.odometry.setPose(s.x, s.y, s.heading);
        robot.autoAim.hive.reset();
        if (s.hiveKnown) robot.autoAim.hive.seed(s.pivotX, s.pivotY, s.yaw, s.scoringUp);
        handoffNote = String.format(Locale.US, "FROM THE AUTO (%.0f s ago): x %.0f in  y %.0f in  heading %.0f deg%s%s.  Back (during INIT) = robot was moved, start from zero",
                s.ageS, s.x / 0.0254, s.y / 0.0254, Math.toDegrees(s.heading),
                s.hiveKnown ? ", HIVE known" : ", HIVE not seen in the auto",
                Math.abs(s.turretDeg) > 3.0 ? String.format(Locale.US, "  WARNING: turret ended %.0f deg off straight", s.turretDeg) : "");
    }

    /** Every button, on the screen. */
    private void addControls() {
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("L stick ...... drive / strafe     R stick X ... turn     L stick click ... slow");
        telemetry.addLine("RT ........... intake in");
        telemetry.addLine("LT ........... OUTTAKE: intake out + transfer back (stops shooting)");
        telemetry.addLine("D-pad LEFT ... TRANSFER ONLY back (hold), intake off (stops shooting)");
        telemetry.addLine("B (tap) ...... TRACKING on / off (starts OFF; off = turret straight ahead)");
        telemetry.addLine("X ............ AUTO shooting on / off (turns tracking on; fires when 1.00-1.40 m + on target)");
        telemetry.addLine("RB ........... MANUAL: shooting ON / OFF (tracking on: each ball waits for the aim)");
        telemetry.addLine("LB ........... MANUAL: flywheel on / off");
        telemetry.addLine("D-pad up/down  MANUAL: hood steeper / flatter (hold)");
        telemetry.addLine("Start / Back . MANUAL: rpm +25 / -25");
        telemetry.addLine("R stick click  MANUAL: SAVE this shot (distance + hood + rpm) for auto");
        telemetry.addLine("A ............ ramp up / down (flip)");
        telemetry.addLine("Y ............ gap between bursts +0.005 s (0.30 wraps to 0.05)");
        telemetry.addLine("B + Y ........ burst time +0.01 s (0.20 wraps to 0.02)");
        telemetry.addLine("D-pad RIGHT .. (free)");
        telemetry.addLine("----------------");
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }
}
