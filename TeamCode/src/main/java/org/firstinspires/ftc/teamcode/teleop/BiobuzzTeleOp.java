package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.ShotPresets;

/**
 * BIOBUZZ TeleOp, team 5011. ONE PERSON runs the whole robot from gamepad 1.
 * (Gamepad 2 does everything gamepad 1 does except drive, if a second person helps.)
 *
 * FULL AUTO (the normal way): the driver only drives and intakes. Once the Limelight has seen our HIVE the turret
 * follows it by itself, also while driving; the flywheel spins while one of our tags is in view; and when the shot
 * would go in and there are balls (the intake has run since the last burst), the indexer opens and it SHOOTS BY ITSELF.
 *
 *   X / B before START .... alliance: X = BLUE, B = RED (remembered)
 *   Right stick button .... auto-aim on / off. Off = everything below works by hand, as before
 *   Back + right stick btn  auto-FIRE on / off. Off = auto-aim still runs, RB shoots when it is ready
 *   D-pad left / right .... while tracking: shift the aim by 1 deg (D-pad up = shift back to 0)
 *   Until the HIVE is seen: turn the turret with the d-pad until the Limelight finds it
 *   B (hold) .............. stops a shot at any time
 *   Back + left stick btn . heading hold on / off (keeps the robot from turning while it strafes)
 *
 * BY HAND:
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
 *   D-pad left / right .... turn the turret (hold)
 *   D-pad up .............. turret back to straight ahead
 *   D-pad down ............ turret heading lock on / off (keeps pointing the same way on the field while you
 *                           turn the robot; uses the odometry)
 *
 *   A ..................... flower ramp DOWN          Back + A ........... save the ramp's position as DOWN
 *   Y ..................... flower ramp REST          Back + Y ........... save the ramp's position as REST
 *                                                     Back + D-pad up/dn . nudge the ramp slowly
 *
 * THE TURRET MUST POINT STRAIGHT AHEAD WHEN INIT IS PRESSED. Set the hood and indexer once with "Shooter Setup",
 * tune the three shots with "Shot Test". Hardware names and tuning numbers live in the subsystem classes.
 */
@Disabled   // 2026-12-05: replaced by "BIOBUZZ TeleOp RED" / "BLUE" (AutoShotTest)
@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
public class BiobuzzTeleOp extends OpMode {

    /** Turret speed while a d-pad side is held, degrees per second. */
    public static final double TURRET_RATE = 120.0;

    private Robot robot;
    private final ShotPresets shots = new ShotPresets();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private boolean slow = false;
    private boolean headingLock = false;
    private boolean autoFire = true;
    private boolean turretWasAuto = false;
    private double lockedFieldDeg = 0.0;   // turret direction on the field while locked

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        telemetry.addLine("BIOBUZZ ready. TURRET MUST POINT STRAIGHT AHEAD NOW.");
        telemetry.addLine("Nothing moves until START.");
        telemetry.addLine(robot.odometry.isPresent()
                ? "Odometry found. Keep the robot still until START."
                : "No 'odom' device: driving works, no heading lock.");
    }

    @Override
    public void init_loop() {
        robot.readSensors();      // the Limelight can find the HIVE before START
        if (gamepad1.xWasPressed()) {
            robot.autoAim.setAlliance(false);
        }
        if (gamepad1.bWasPressed()) {
            robot.autoAim.setAlliance(true);
        }
        telemetry.addLine("TURRET STRAIGHT AHEAD. Keep the robot still.");
        telemetry.addLine(">>> " + (robot.autoAim.isRed() ? "RED" : "BLUE") + " <<<   (X = BLUE, B = RED)");
        telemetry.addLine("AFTER START IT AIMS AND SHOOTS BY ITSELF: hands clear.");
        telemetry.addData("limelight", robot.vision.isPresent()
                ? (robot.vision.isConnected() ? "connected" : "NOT CONNECTED") : "not in the configuration");
        telemetry.addData("tags", robot.autoAim.hive.lastTagIds());
        robot.odometry.addTelemetry(telemetry);   // push the robot forward: x goes up; left: y goes up
    }

    @Override
    public void start() {
        loopTimer.reset();
        GamepadUtil.clearPresses(gamepad1, gamepad2);
        robot.shooter.start();
        robot.turret.setTargetDeg(0.0);
        robot.turret.enable();
        robot.flowerRamp.hold();          // power the ramp where it was left, so it does not sink
    }

    @Override
    public void loop() {
        double seconds = loopTimer.seconds();
        loopTimer.reset();
        robot.readSensors();   // odometry + battery, once, before anything uses them

        // ---- buttons: each "WasPressed" is read exactly once per loop (reading it clears it) ----
        boolean back = gamepad1.back || gamepad2.back;
        boolean slowPressed = gamepad1.leftStickButtonWasPressed();
        boolean autoPressed = gamepad1.rightStickButtonWasPressed() | gamepad2.rightStickButtonWasPressed();
        boolean trimLeft = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
        boolean trimRight = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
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
        if (slowPressed && back) {
            robot.headingHold.toggle();
        } else if (slowPressed) {
            slow = !slow;
        }
        robot.driveHolding(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, slow);

        // ---- auto-aim: steers the turret, says when the shot would go in ----
        if (autoPressed) {
            if (back) {
                autoFire = !autoFire;
            } else {
                robot.autoAim.setEnabled(!robot.autoAim.isEnabled());
            }
        }
        boolean tracking = robot.autoAim.isTracking();
        if (tracking && !back) {
            if (trimLeft) robot.autoAim.trimDeg = Range.clip(robot.autoAim.trimDeg + 1.0, -15.0, 15.0);   // left = CCW = positive
            if (trimRight) robot.autoAim.trimDeg = Range.clip(robot.autoAim.trimDeg - 1.0, -15.0, 15.0);
            if (turretHome) robot.autoAim.trimDeg = 0.0;
        }
        robot.autoAim.update();
        tracking = robot.autoAim.isTracking();
        boolean auto = robot.autoAim.isEnabled();
        robot.shooter.setAim(auto, robot.autoAim.isReady(),
                auto && (robot.autoAim.seesTag() || robot.autoAim.isReady()), autoFire);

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
        double in = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
        double out = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
        robot.shooter.update(robot.autoAim.rpm(shots.rpm()), robot.autoAim.hood(shots.hood()), in, out, pushDown);

        // ---- turret, by hand (auto-aim has it while tracking) ----
        if (tracking) {
            headingLock = false;
            turretWasAuto = true;
        } else {
            if (turretWasAuto) {
                robot.turret.setTargetDeg(robot.turret.getAngleDeg());   // taken over by hand: stop where it is
                turretWasAuto = false;
            }
            if (!back) {
                if (turretHome) {
                    headingLock = false;
                    robot.turret.setTargetDeg(0.0);
                }
                if (lockPressed && robot.odometry.isReady()) {
                    headingLock = !headingLock;
                    lockedFieldDeg = robot.turret.getTargetDeg() + headingDeg();
                }
            }
            double turretStep = (turretLeft ? 1.0 : 0.0) - (turretRight ? 1.0 : 0.0);   // left = CCW = positive
            turretStep *= TURRET_RATE * seconds;
            if (headingLock && !robot.odometry.isReady()) {
                headingLock = false;   // odometry fault: stop trusting the heading, hold where we are
            }
            if (headingLock) {
                lockedFieldDeg = wrap(lockedFieldDeg + turretStep);
                robot.turret.setTargetDirection(lockedFieldDeg - headingDeg());
                if (robot.turret.atLimit()) {
                    // waiting at a limit: keep the lock where the turret really points, so the d-pad has no dead time
                    lockedFieldDeg = wrap(robot.turret.getTargetDeg() + headingDeg());
                }
            } else {
                robot.turret.setTargetDeg(robot.turret.getTargetDeg() + turretStep);
            }
        }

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
        telemetry.addData("auto-fire", "%s  %s", autoFire ? "ON" : "off (RB shoots)", robot.shooter.isLoaded() ? "balls expected" : "empty: intake more");
        if (!tracking) {
            shots.addTelemetry(telemetry);
        }
        telemetry.addData("speed", slow ? "SLOW" : "full");
        if (headingLock) {
            telemetry.addLine("turret heading LOCK on");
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
