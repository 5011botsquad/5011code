package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.Flywheel;
import org.firstinspires.ftc.teamcode.Robot.Turret;

/**
 * Shooter Setup, gamepad 1: checks the flywheel and turret motors and their controllers.
 * (The hood and indexer servos are done in "Servo Calibration".)
 *
 * FLYWHEEL
 *   Y ......... AUTO-TUNE the feed-forward: runs the wheel at two fixed powers (about 3 s each), measures the rpm,
 *               works out the numbers and saves them on the Control Hub. No balls in the shooter. B aborts.
 *   RB (hold) . spin at the test speed with the normal controller (d-pad up / down +/- 250 rpm): "actual"
 *               should sit within ~50 of "target" and show READY.
 *   The ball must be thrown UP over the wheel; if the wheel spins the other way, flip Flywheel.DIRECTION.
 *
 * TURRET (it must point straight ahead at INIT): d-pad left = go to +30 deg, d-pad right = -30, left bumper = 0.
 *   +30 must turn it to the LEFT (counter-clockwise from above); if not, flip Turret.DIRECTION.
 *   Watch "error": if it overshoots and wobbles, lower KP or raise KD in Turret.java; if it stops short, raise KS or KI.
 */
@TeleOp(name = "Shooter Setup", group = "BIOBUZZ")
public class ShooterSetup extends OpMode {

    // auto-tune: three fixed powers (as if on 12 V), settle, then average; then a coast-down from the last one
    private static final double[] TUNE_POWER = {0.40, 0.60, 0.80};
    private static final double SETTLE_S = 2.0, MEASURE_S = 1.0;
    /** Coast-down: time for the wheel to fall from COAST_HI to COAST_LO rpm with the power off (more = less drag). */
    private static final double COAST_HI = 2500.0, COAST_LO = 1250.0, COAST_MAX_S = 15.0;

    private Flywheel flywheel;
    private Turret turret;
    private VoltageSensor battery;
    private double testRpm = 3000.0;

    private int tuneStep = -1;              // -1 = not tuning, 0 / 1 = which power
    private final ElapsedTime tuneTimer = new ElapsedTime();
    private final double[] tuneRpm = new double[3];
    private int coastPhase = 0;            // 0 off, 1 waiting to fall below COAST_HI, 2 timing down to COAST_LO
    private final ElapsedTime coastTimer = new ElapsedTime();
    private double fitKs = 0.0, fitKv = 0.0;
    private String fitText = "";
    private double rpmSum = 0.0;
    private int rpmCount = 0;
    private String tuneResult = "";

    @Override
    public void init() {
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        telemetry.addLine("SHOOTER SETUP. Turret straight ahead now.");
    }

    @Override
    public void start() {
        GamepadUtil.clearPresses(gamepad1, gamepad2);
        turret.setTargetDeg(0.0);
        turret.enable();
    }

    @Override
    public void loop() {
        if (battery != null) {
            flywheel.setBatteryVolts(battery.getVoltage());
        }
        boolean y = gamepad1.yWasPressed(), b = gamepad1.bWasPressed();
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed();
        boolean home = gamepad1.leftBumperWasPressed();

        // ---- flywheel ----
        if (up) testRpm = Math.min(testRpm + 250.0, 5500.0);
        if (down) testRpm = Math.max(testRpm - 250.0, 500.0);

        if (y && tuneStep < 0 && flywheel.isPresent()) {
            startStep(0);
            tuneResult = "auto-tune running...";
        }
        if (b && (tuneStep >= 0 || coastPhase > 0)) {
            tuneStep = -1;
            coastPhase = 0;
            flywheel.setOpenLoop(-1.0);
            tuneResult = "auto-tune aborted";
        }
        if (tuneStep >= 0) {
            runTune();
        } else if (coastPhase > 0) {
            runCoast();
        } else {
            flywheel.setRpm(gamepad1.right_bumper ? testRpm : 0.0);
        }

        // ---- turret ----
        if (left) turret.setTargetDeg(30.0);
        if (right) turret.setTargetDeg(-30.0);
        if (home) turret.setTargetDeg(0.0);

        turret.update();
        flywheel.update();

        telemetry.addLine("Y = flywheel AUTO-TUNE (B aborts) | RB hold = flywheel at test rpm (d-pad up/down)");
        telemetry.addLine("turret: d-pad L +30, R -30, LB 0");
        if (!tuneResult.isEmpty()) {
            telemetry.addLine(tuneResult);
        }
        telemetry.addData("feed-forward", flywheel.feedForwardText());
        telemetry.addData("test rpm", "%.0f", testRpm);
        flywheel.addTelemetry(telemetry);
        if (battery != null) {
            telemetry.addData("battery", "%.1f V", battery.getVoltage());
        }
        turret.addTelemetry(telemetry);
    }

    @Override
    public void stop() {
        flywheel.stop();
        turret.stop();
    }

    private void startStep(int step) {
        tuneStep = step;
        flywheel.setOpenLoop(TUNE_POWER[step]);
        tuneTimer.reset();
        rpmSum = 0.0;
        rpmCount = 0;
    }

    private void runTune() {
        double t = tuneTimer.seconds();
        if (t > SETTLE_S) {
            rpmSum += flywheel.getRpm();
            rpmCount++;
        }
        tuneResult = String.format(java.util.Locale.US, "auto-tune: power %.2f, %.1f s ...", TUNE_POWER[tuneStep], t);
        if (t < SETTLE_S + MEASURE_S) {
            return;
        }
        tuneRpm[tuneStep] = rpmCount > 0 ? rpmSum / rpmCount : 0.0;
        if (tuneStep < TUNE_POWER.length - 1) {
            startStep(tuneStep + 1);
            return;
        }
        // done: least-squares line power = ks + kv * rpm through the three points
        tuneStep = -1;
        int n = TUNE_POWER.length;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            sx += tuneRpm[i]; sy += TUNE_POWER[i]; sxx += tuneRpm[i] * tuneRpm[i]; sxy += tuneRpm[i] * TUNE_POWER[i];
        }
        double den = n * sxx - sx * sx;
        if (tuneRpm[0] <= 0.0 || tuneRpm[n - 1] < tuneRpm[0] + 500.0 || Math.abs(den) < 1e-9) {
            flywheel.setOpenLoop(-1.0);
            tuneResult = String.format(java.util.Locale.US,
                    "AUTO-TUNE FAILED: %.0f / %.0f / %.0f rpm at %.2f / %.2f / %.2f. Check the encoder and that the wheel turns. Nothing saved.",
                    tuneRpm[0], tuneRpm[1], tuneRpm[2], TUNE_POWER[0], TUNE_POWER[1], TUNE_POWER[2]);
            return;
        }
        fitKv = (n * sxy - sx * sy) / den;
        fitKs = (sy - fitKv * sx) / n;
        flywheel.saveFeedForward(fitKs, fitKv);
        fitText = String.format(java.util.Locale.US,
                "SAVED: %.0f / %.0f / %.0f rpm at %.2f / %.2f / %.2f -> ~%.0f rpm at full power. Drag takes %.0f%% power (normal 3-6%%).",
                tuneRpm[0], tuneRpm[1], tuneRpm[2], TUNE_POWER[0], TUNE_POWER[1], TUNE_POWER[2],
                (1.0 - fitKs) / fitKv, fitKs * 100.0);
        // coast-down: power off, time the fall from COAST_HI to COAST_LO
        flywheel.setOpenLoop(0.0);
        coastPhase = 1;
        coastTimer.reset();
        tuneResult = fitText + "  Coast-down test running, keep clear...";
    }

    private void runCoast() {
        double rpm = flywheel.getRpm();
        if (coastPhase == 1 && rpm < COAST_HI) {
            coastPhase = 2;
            coastTimer.reset();
        } else if (coastPhase == 2 && rpm < COAST_LO) {
            double s = coastTimer.seconds();
            coastPhase = 0;
            flywheel.setOpenLoop(-1.0);
            String verdict;
            if (fitKs > 0.12) {
                verdict = "Drag is high. To see where it is: take the belt off and run Y again (that measures the motor alone, "
                        + "normal is 3-6%). The rest is the belt: 16T pulleys bend HTD5 hard, and a misaligned pulley makes the belt "
                        + "ride a flange. Shooting still works, it only lowers top speed. PUT THE BELT BACK and run Y again after.";
            } else {
                verdict = "Drag is normal.";
            }
            tuneResult = fitText + String.format(java.util.Locale.US, "  Coast %.0f->%.0f rpm in %.1f s. ", COAST_HI, COAST_LO, s) + verdict;
        } else if (coastTimer.seconds() > COAST_MAX_S) {
            coastPhase = 0;
            flywheel.setOpenLoop(-1.0);
            tuneResult = fitText + "  Coast-down: very slow to stop (good, little friction).";
        }
    }
}
