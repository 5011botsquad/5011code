package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.ShotPresets;

import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * Shot Test, one person, gamepad 1. Five tests:
 *
 *   1 CLOSE ....... robot facing the HIVE, turret axis 0.60 m from the point on the tiles under the CELL opening
 *   2 MID ......... the same, 1.00 m
 *   3 FAR ......... 1.35 m, but NOT straight on: the robot hits the wall there (the CELL spot is ~45 cm in front of
 *                   the HIVE centre, the wall 183 cm). Park ~40 deg off to the side, still 1.35 m from the spot.
 *   4 SIDE LEFT ... MID distance, robot turned so the HIVE is 45 deg to its LEFT: turret goes to +45
 *   5 SIDE RIGHT .. MID distance, HIVE 45 deg to its RIGHT: turret goes to -45
 *   (the side tests use the MID shot, so they check the turret aim and that nothing changes side to side)
 *
 * Measure from the TURRET's centre (the middle of the round turret plate), level along the tiles, to the spot
 * straight under the middle of the upward CELL's opening.
 *
 *   X ..................... next test
 *   Left stick / right X .. drive (to place the robot); left stick button = slow
 *   Right trigger ......... intake + transfer in       Left trigger ... intake out       B (hold) ... push down
 *   Left bumper ........... flywheel on / off          Right bumper ... SHOOT
 *   D-pad up / down ....... this shot's speed +/- 25 rpm
 *   D-pad right / left .... this shot's hood +/- 0.5 deg (right = flatter = longer, left = steeper)
 *   Back + d-pad l / r .... fine-aim the turret 1 deg
 *   Y ..................... log the last shot as IN       A ... log it as a MISS
 *   Back + X .............. feed mode: VOLLEY (all 4 at once) <-> PACED (one ball, wait for the wheel, next)
 *   Back + Y .............. volley feed power 5% slower (60% wraps to 100%)
 *   Back + left bumper .... SAVE the shots (they are what the TeleOp uses)
 *
 * Every logged shot also goes in a file on the Control Hub: FIRST/settings/shot_test_log.txt.
 * Tuning order: rpm first (short = more rpm), then the hood if the ball arrives too flat or too steep.
 */
@TeleOp(name = "Shot Test", group = "BIOBUZZ")
public class ShotTest extends OpMode {

    public static final double SIDE_DEG = 45.0;
    public static final double RPM_STEP = 25.0;
    public static final double HOOD_STEP = 0.5;

    private static final String[] TESTS = {"CLOSE", "MID", "FAR", "SIDE LEFT", "SIDE RIGHT"};
    private static final int[] TEST_SHOT = {0, 1, 2, 1, 1};
    private static final double[] TEST_TURRET = {0.0, 0.0, 0.0, SIDE_DEG, -SIDE_DEG};

    private Robot robot;
    private final ShotPresets shots = new ShotPresets();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private int test = 0;
    private double turretTrim = 0.0;
    private boolean slow = false;
    private final int[] made = new int[TESTS.length];
    private final int[] missed = new int[TESTS.length];
    private String note = "";

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        telemetry.addLine("SHOT TEST. TURRET MUST POINT STRAIGHT AHEAD NOW.");
        telemetry.addLine("Nothing moves until START.");
    }

    @Override
    public void start() {
        loopTimer.reset();
        GamepadUtil.clearPresses(gamepad1, gamepad2);
        robot.shooter.start();
        robot.turret.enable();
        selectTest(0);
    }

    @Override
    public void loop() {
        double seconds = loopTimer.seconds();
        loopTimer.reset();
        robot.readSensors();

        boolean back = gamepad1.back;
        boolean nextTest = gamepad1.xWasPressed();
        boolean spinPressed = gamepad1.leftBumperWasPressed();
        boolean shootPressed = gamepad1.rightBumperWasPressed();
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed();
        if (back && nextTest) {
            robot.shooter.toggleVolley();
            nextTest = false;
        }
        boolean logIn = gamepad1.yWasPressed(), logMiss = gamepad1.aWasPressed();
        if (back && logIn) {
            robot.shooter.cycleFeedPower();
            logIn = false;
        }
        if (gamepad1.leftStickButtonWasPressed()) {
            slow = !slow;
        }

        robot.driveHolding(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, slow);

        if (nextTest && !robot.shooter.isShooting()) {
            selectTest((test + 1) % TESTS.length);
        }

        if (back) {
            if (left) turretTrim += 1.0;      // left = CCW = positive
            if (right) turretTrim -= 1.0;
            if (spinPressed) {
                shots.save();
                note = "SHOTS SAVED";
            }
        } else {
            if (up) shots.trimRpm(+RPM_STEP);
            if (down) shots.trimRpm(-RPM_STEP);
            if (right) shots.trimHood(+HOOD_STEP);
            if (left) shots.trimHood(-HOOD_STEP);
            if (spinPressed) robot.shooter.toggleFlywheel();
        }
        if (shootPressed) {
            robot.shooter.shoot();
        }
        if (logIn) {
            made[test]++;
            log("IN");
        }
        if (logMiss) {
            missed[test]++;
            log("MISS");
        }

        robot.turret.setTargetDeg(TEST_TURRET[test] + turretTrim);
        robot.shooter.update(shots.rpm(), shots.hood(),
                gamepad1.right_trigger, gamepad1.left_trigger, gamepad1.b);
        robot.update();

        // ---- driver station ----
        telemetry.addData("TEST", "%d of %d: %s   (X = next)", test + 1, TESTS.length, TESTS[test]);
        telemetry.addData("FEED MODE", "%s   (Back+X mode, Back+Y power)", robot.shooter.feedModeText());
        telemetry.addLine(placement());
        shots.addTelemetry(telemetry);
        telemetry.addData("turret aim", "%.0f deg  (trim %+.0f)", TEST_TURRET[test] + turretTrim, turretTrim);
        telemetry.addData("score", "%d in / %d miss this test", made[test], missed[test]);
        if (!note.isEmpty()) {
            telemetry.addLine(note);
        }
        robot.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }

    private void selectTest(int t) {
        test = t;
        shots.select(TEST_SHOT[t]);
        turretTrim = 0.0;
        note = "";
    }

    private String placement() {
        double d = ShotPresets.DISTANCE_M[TEST_SHOT[test]];
        if (TEST_TURRET[test] > 0) {
            return String.format(Locale.US, "Place: turret %.2f m from under the opening, HIVE 45 deg to the robot's LEFT", d);
        } else if (TEST_TURRET[test] < 0) {
            return String.format(Locale.US, "Place: turret %.2f m from under the opening, HIVE 45 deg to the robot's RIGHT", d);
        }
        return String.format(Locale.US, "Place: turret %.2f m from under the opening, robot FACING the HIVE", d);
    }

    private void log(String result) {
        String line = String.format(Locale.US, "%s %s %s rpm %.0f hood %.1f turret %.1f actual_rpm_now %.0f%n",
                TESTS[test], robot.shooter.feedModeText(), result, shots.rpm(), shots.hood(), robot.turret.getAngleDeg(), robot.flywheel.getRpm());
        try (FileWriter w = new FileWriter(AppUtil.getInstance().getSettingsFile("shot_test_log.txt"), true)) {
            w.write(line);
            note = "logged " + result;
        } catch (IOException e) {
            note = "could not write the log file";
        }
    }
}
