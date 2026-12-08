package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;
import org.firstinspires.ftc.teamcode.Robot.ShotPresets;

/**
 * Auto Shoot, gamepad 1. The driver drives and intakes; the SHOOTING IS FULLY AUTOMATIC, there is no shoot button.
 *
 *   While one of our tags is in view the flywheel spins. As soon as the aim is ready (tags in view, turret on target,
 *   in range, flywheel at speed) the indexer opens and the transfer feeds the balls up. When it loses the tags or the
 *   aim (no tag used for SIGHT_TIMEOUT_S), it stops feeding and closes the indexer. Why it waits is written to the
 *   robot's log once a second (lines tagged AutoAim and Shooter). Then it does it again when it is ready again.
 *
 *   Alliance ............. picked by itself from the first tags it sees (red 30 - 37, blue 38 - 45).
 *                          Check it on the screen: X = BLUE, B = RED before START changes it
 *   Left stick ........... drive / strafe        Right stick X ... turn        Left stick button ... slow mode
 *   Right trigger ........ intake + transfer in  Left trigger .... intake out
 *   B (hold) ............. push down / STOP SHOOTING (nothing opens while it is held)
 *   Left bumper .......... turret AUTO <-> MANUAL. Manual: it does not shoot (no aim to check)
 *   D-pad left / right ... manual, or until the tags are found: hold to turn the turret. Auto: shift the aim 1 deg
 *   D-pad up ............. manual: turret straight ahead. Auto: aim shift back to 0
 *   A .................... flower ramp: one press flips it down / up (it never moves by itself)
 *   Y .................... gap between bursts 0.005 s longer (0.30 wraps to 0.05)
 *   B + Y ................ burst time 0.01 s longer (0.20 wraps to 0.02): set it so each burst sends ONE ball
 */
@Disabled   // 2026-12-05: shot by itself from the start; the TeleOp now starts in MANUAL (X for auto)
@TeleOp(name = "Auto Shoot", group = "BIOBUZZ")
public class AutoShoot extends OpMode {

    /** No tag used for this long: stop feeding and close the indexer. */
    public static final double SIGHT_TIMEOUT_S = 0.8;
    public static final double TURRET_RATE = 120.0;

    private Robot robot;
    private final ShotPresets shots = new ShotPresets();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean slow = false;
    private boolean turretWasAuto = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        robot.autoAim.sightTimeoutS = SIGHT_TIMEOUT_S;
        robot.autoAim.setEnabled(true);
        robot.shooter.setContinuous(true);
    }

    @Override
    public void init_loop() {
        robot.readSensors();
        if (gamepad1.xWasPressed()) robot.autoAim.setAlliance(false);
        if (gamepad1.bWasPressed()) robot.autoAim.setAlliance(true);
        telemetry.addLine("AUTO SHOOT: IT SHOOTS BY ITSELF AFTER START. Hands clear.");
        telemetry.addLine("TURRET STRAIGHT AHEAD. Keep the robot still.");
        telemetry.addLine("Before START: X = BLUE, B = RED (or it picks from the first tags it sees)");
        addControls();
        robot.autoAim.addTelemetry(telemetry);
        robot.odometry.addTelemetry(telemetry);
    }

    /** The button list, at the top of the screen. */
    private void addControls() {
        telemetry.addLine("--- CONTROLS ---");
        telemetry.addLine("L stick drive | R stick turn | L stick click slow");
        telemetry.addLine("RT intake | LT spit | B hold = STOP SHOOTING");
        telemetry.addLine("LB turret AUTO/MANUAL | D-pad L/R turn (manual) or aim 1 deg | D-pad up center/reset");
        telemetry.addLine("A ramp up/down (flip) | Y gap between bursts +0.005 s (0.30 wraps to 0.05)");
        telemetry.addLine("B + Y burst time +0.01 s (0.20 wraps to 0.02)");
        telemetry.addLine("Shooting is automatic: no shoot button");
        telemetry.addLine("----------------");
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
        robot.readSensors();

        if (gamepad1.leftStickButtonWasPressed()) slow = !slow;
        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed(), up = gamepad1.dpadUpWasPressed();
        boolean pushDown = gamepad1.b;
        if (gamepad1.leftBumperWasPressed()) {
            robot.autoAim.setEnabled(!robot.autoAim.isEnabled());   // turret auto <-> manual
        }
        boolean manual = !robot.autoAim.isEnabled();

        robot.driveHolding(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, slow);

        // ---- aim ----
        boolean tracking = robot.autoAim.isTracking();
        if (tracking) {
            if (left) robot.autoAim.trimDeg = Math.min(robot.autoAim.trimDeg + 1.0, 15.0);
            if (right) robot.autoAim.trimDeg = Math.max(robot.autoAim.trimDeg - 1.0, -15.0);
            if (up) robot.autoAim.trimDeg = 0.0;
        }
        robot.autoAim.update();
        tracking = robot.autoAim.isTracking();
        if (tracking) {
            turretWasAuto = true;
        } else {
            if (turretWasAuto) {
                robot.turret.setTargetDeg(robot.turret.getAngleDeg());   // lost it: stop where it is
                turretWasAuto = false;
            }
            double step = ((gamepad1.dpad_left ? 1.0 : 0.0) - (gamepad1.dpad_right ? 1.0 : 0.0)) * TURRET_RATE * seconds;
            robot.turret.setTargetSpeed(0.0);
            robot.turret.setTargetDeg(robot.turret.getTargetDeg() + step);
            if (manual && up) {
                robot.turret.setTargetDeg(0.0);   // straight ahead
            }
        }

        // ---- shooting: automatic (never in manual) ----
        boolean ready = !manual && robot.autoAim.isReady();
        robot.shooter.setAim(true, ready, !manual && (robot.autoAim.seesTag() || ready), false);
        robot.shooter.update(robot.autoAim.rpm(shots.rpm()), robot.autoAim.hood(shots.hood()),
                gamepad1.right_trigger, gamepad1.left_trigger, pushDown);

        // ---- flower ramp ----
        if (gamepad1.aWasPressed()) robot.flowerRamp.toggle();

        if (gamepad1.yWasPressed()) {
            if (gamepad1.b) robot.shooter.cycleBurstTime();   // B + Y: burst 0.01 s longer (1 ball per burst)
            else robot.shooter.cycleGapTime();                // Y: gap between bursts 0.005 s longer
        }

        robot.update();

        telemetry.addLine(manual ? "TURRET MANUAL (LB = auto): d-pad turns it, not shooting"
                : pushDown ? "B HELD: not shooting" : ready ? "SHOOTING / READY" : "waiting for a clear shot");
        telemetry.addData("burst", "%.2f s on (B+Y +0.01)   gap %.3f s (Y +0.005)", robot.shooter.getBurstTime(), robot.shooter.getGapTime());
        telemetry.addData("speed", slow ? "SLOW" : "full");
        addControls();
        robot.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.stop();
        }
    }
}
