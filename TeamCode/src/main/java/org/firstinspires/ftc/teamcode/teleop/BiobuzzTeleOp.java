package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.ShotPresets;

/**
 * BIOBUZZ TeleOp, team 5011. ONE PERSON runs the whole robot from gamepad 1. (Gamepad 2 does everything gamepad 1
 * does except drive, if a second person helps.)
 *
 *   DURING INIT: X ........ which HIVE the Limelight looks for: ANY -> RED -> BLUE (remembered)
 *
 *   Left stick ............ drive forward / back and strafe
 *   Right stick X ......... turn
 *   Left stick button ..... slow mode on / off
 *
 *   Right trigger ......... intake + transfer in together (balls queue up against the closed indexer)
 *   Left trigger .......... intake out (spit)
 *   B (hold) .............. push down: transfer backwards + intake out, clears a jam (also cancels a shot)
 *
 *   Right bumper .......... SHOOT: flywheel up to speed, push the balls down off the indexer, open it,
 *                           feed them all through, close it. The flywheel keeps spinning afterwards.
 *   Left bumper ........... flywheel on / off (pre-spin on the way there; off to save battery)
 *   X ..................... next shot: CLOSE -> MID -> FAR (flywheel speed + hood angle, see ShotPresets)
 *
 *   D-pad left / right .... turn the turret (hold). While AUTO-AIM sees the CELL: fine-trim the aim instead
 *   D-pad up .............. turret back to straight ahead (auto-aim off)
 *   D-pad down ............ AUTO-AIM on / off. With the CELL in the Limelight's view the turret points at it and,
 *                           once Shot Test has taught the distances, the flywheel speed + hood are picked for you
 *                           ("shot AUTO"). With no CELL in view it holds the last direction on the field (heading
 *                           lock, odometry). With no Limelight it is the plain heading lock.
 *
 *   A ..................... flower ramp DOWN          Back + A ........... save the ramp's position as DOWN
 *   Y ..................... flower ramp REST          Back + Y ........... save the ramp's position as REST
 *                                                     Back + D-pad up/dn . nudge the ramp slowly
 *
 * THE TURRET MUST POINT STRAIGHT AHEAD WHEN INIT IS PRESSED. Set the hood and indexer once with "Shooter Setup",
 * tune the three shots with "Shot Test". Hardware names and tuning numbers live in the subsystem classes.
 */
@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public class BiobuzzTeleOp extends OpMode {

    /** Turret speed while a d-pad side is held, degrees per second. */
    public static final double TURRET_RATE = 120.0;
    /** Aim trim speed while a d-pad side is held during auto-aim, degrees per second. */
    public static final double AIM_TRIM_RATE = 10.0;
    /** Auto-aim ignores aim changes smaller than this, so the turret does not twitch on camera noise. */
    public static final double AIM_DEADBAND_DEG = 0.4;

    private Robot robot;
    private final ShotPresets shots = new ShotPresets();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private boolean slow = false;
    private boolean aim = false;           // auto-aim (Limelight), falling back to the heading lock
    private double lockedFieldDeg = 0.0;   // turret direction on the field while locked
    private double aimTrimDeg = 0.0;       // driver's fine trim on the Limelight aim (+ = left)

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            robot.vision.nextHive();
        }
        telemetry.addLine("BIOBUZZ ready. TURRET MUST POINT STRAIGHT AHEAD NOW.");
        telemetry.addLine("Nothing moves until START.");
        telemetry.addLine(robot.odometry.isPresent()
                ? "Odometry found. Keep the robot still until START."
                : "No 'odom' device: driving works, no heading lock.");
        telemetry.addData("Limelight HIVE", robot.vision.isPresent()
                ? robot.vision.getHive() + "   (X = change)" : "no Limelight in the configuration");
        telemetry.addData("auto shot", shots.hasAutoTable() ? "taught" : "not taught yet (Shot Test, Back + Y)");
    }

    @Override
    public void start() {
        loopTimer.reset();
        GamepadUtil.clearPresses(gamepad1, gamepad2);
        robot.shooter.start();
        robot.turret.setTargetDeg(0.0);
        robot.turret.enable();
    }

    @Override
    public void loop() {
        double seconds = loopTimer.seconds();
        loopTimer.reset();
        robot.readSensors();   // odometry + battery, once, before anything uses them

        // ---- buttons: each "WasPressed" is read exactly once per loop (reading it clears it) ----
        boolean back = gamepad1.back || gamepad2.back;
        boolean slowPressed = gamepad1.leftStickButtonWasPressed();
        boolean shootPressed = gamepad1.rightBumperWasPressed() | gamepad2.rightBumperWasPressed();
        boolean spinPressed = gamepad1.leftBumperWasPressed() | gamepad2.leftBumperWasPressed();
        boolean nextShot = gamepad1.xWasPressed() | gamepad2.xWasPressed();
        boolean turretHome = gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed();
        boolean lockPressed = gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed();
        boolean aPressed = gamepad1.aWasPressed() | gamepad2.aWasPressed();
        boolean yPressed = gamepad1.yWasPressed() | gamepad2.yWasPressed();
        boolean pushDown = gamepad1.b || gamepad2.b;
        boolean turretLeft = gamepad1.dpad_left || gamepad2.dpad_left;
        boolean turretRight = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean dpadUp = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean dpadDown = gamepad1.dpad_down || gamepad2.dpad_down;

        // ---- drive (gamepad 1 only, robot-centric) ----
        if (slowPressed) {
            slow = !slow;
        }
        robot.drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, slow);

        // ---- shooter ----
        if (nextShot) {
            shots.cycle();
        }
        if (spinPressed) {
            robot.shooter.toggleFlywheel();
        }
        if (shootPressed) {
            robot.shooter.shoot();
        }
        // ---- turret ----
        boolean odoOk = robot.odometry.isReady();
        if (!back) {
            if (turretHome) {
                aim = false;
                robot.turret.setTargetDeg(0.0);
            }
            if (lockPressed && (robot.vision.isPresent() || odoOk)) {
                aim = !aim;
                aimTrimDeg = 0.0;
                lockedFieldDeg = robot.turret.getTargetDeg() + (odoOk ? headingDeg() : 0.0);
            }
        }
        double dpadTurn = (turretLeft ? 1.0 : 0.0) - (turretRight ? 1.0 : 0.0);   // left = CCW = positive
        boolean sees = aim && robot.vision.hasTarget();
        if (sees) {
            // Limelight sees the CELL: point at it; the d-pad trims the aim
            aimTrimDeg += dpadTurn * AIM_TRIM_RATE * seconds;
            double want = robot.vision.aimTurretDeg() + aimTrimDeg;
            if (Math.abs(want - robot.turret.getTargetDeg()) > AIM_DEADBAND_DEG) {
                robot.turret.setTargetDirection(want);
            }
            if (odoOk) {
                lockedFieldDeg = wrap(robot.turret.getTargetDeg() + headingDeg());   // fallback if the CELL is lost
            }
        } else if (aim && odoOk) {
            // no CELL in view: hold the last direction on the field (heading lock)
            lockedFieldDeg = wrap(lockedFieldDeg + dpadTurn * TURRET_RATE * seconds);
            robot.turret.setTargetDirection(lockedFieldDeg - headingDeg());
            if (robot.turret.atLimit()) {
                // waiting at a limit: keep the lock where the turret really points, so the d-pad has no dead time
                lockedFieldDeg = wrap(robot.turret.getTargetDeg() + headingDeg());
            }
        } else {
            robot.turret.setTargetDeg(robot.turret.getTargetDeg() + dpadTurn * TURRET_RATE * seconds);
        }

        // ---- shot: AUTO from the Limelight when it sees the CELL and the distances are taught, else the preset ----
        boolean autoShot = sees && shots.hasAutoTable();
        double shotRpm = autoShot ? shots.autoRpm(robot.vision.getElevationDeg()) : shots.rpm();
        double shotHood = autoShot ? shots.autoHood(robot.vision.getElevationDeg()) : shots.hood();
        double in = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
        double out = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
        robot.shooter.update(shotRpm, shotHood, in, out, pushDown);

        // ---- flower ramp ----
        if (aPressed) {
            if (back) {
                robot.flowerRamp.saveCurrentAsDown();
            } else {
                robot.flowerRamp.down();
            }
        } else if (yPressed) {
            if (back) {
                robot.flowerRamp.saveCurrentAsRest();
            } else {
                robot.flowerRamp.rest();
            }
        }
        if (back && dpadUp) {
            robot.flowerRamp.nudge(+1, seconds);
        } else if (back && dpadDown) {
            robot.flowerRamp.nudge(-1, seconds);
        }

        // ---- sensors + the turret / flywheel controllers, after every target is set ----
        robot.update();

        // ---- driver station ----
        if (autoShot) {
            telemetry.addData("shot", "AUTO  %.0f rpm  hood %.1f deg", shotRpm, shotHood);
        } else {
            shots.addTelemetry(telemetry);
        }
        telemetry.addData("speed", slow ? "SLOW" : "full");
        if (aim) {
            telemetry.addData("AUTO-AIM", sees ? "on CELL  (trim %+.1f deg)" : odoOk ? "no CELL: holding direction" : "no CELL",
                    aimTrimDeg);
        }
        robot.addTelemetry(telemetry);
        telemetry.addData("loop", "%.0f ms", seconds * 1000.0);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private double headingDeg() {
        return Math.toDegrees(robot.odometry.getHeadingRadians());
    }

    /** Angle into -180 .. 180. */
    private static double wrap(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }
}
