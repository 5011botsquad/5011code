package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.Robot.GamepadUtil;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.CalibratedServo;
import org.firstinspires.ftc.teamcode.Robot.FlowerRamp;
import org.firstinspires.ftc.teamcode.Robot.Hood;
import org.firstinspires.ftc.teamcode.Robot.Indexer;

/**
 * Servo Calibration, gamepad 1. For the three goBILDA servos: flower ramp and indexer (300 deg torque servos) and
 * hood (5-TURN servo: its 28 deg of hood are under a tenth of the servo's range, so nudge it gently).
 * Do it once after fitting a servo (or after taking its part off); the ends are saved on the Control Hub.
 *
 * Why: the servo only turns 300 deg and the part needs a big share of that (ramp 172.5, hood 169, indexer 43).
 * If the part went on at a random spline position, its travel can run past the end of the servo's range.
 *
 * For EACH servo (X picks which one):
 *   1. Take the part off the servo's spline (ramp gear / hood pinion / indexer paddle), or loosen its hub.
 *   2. Back + A: the servo goes to the MIDDLE of its 300 deg.
 *   3. Put the part back on at the MIDDLE of its own travel, without turning the servo:
 *        ramp ..... half way between the floor and its rest position
 *        hood ..... half way between its two stops
 *        indexer .. half way open (about 20 deg from closed)
 *   4. Left stick Y moves the servo slowly (push further = faster). Go to the first end and press Y,
 *      then to the second end and press A. Stop just SHORT of any hard stop, so the servo never stalls on it:
 *        ramp ..... Y = DOWN (on the floor)      A = REST (up, clear of the transfer)
 *        hood ..... Y = STEEP (back stop)        A = FLAT (front stop)
 *        indexer .. Y = CLOSED (over ball 1)     A = OPEN (swung clear of the riser)
 *   5. D-pad up / down: go to the two saved ends to check them.
 * Until both ends of a servo are saved, the TeleOp leaves that servo alone.
 */
@TeleOp(name = "Servo Calibration", group = "BIOBUZZ")
public class ServoCalibration extends OpMode {

    private static final String[] NAMES = {"RAMP", "HOOD", "INDEXER"};
    private static final String[][] ENDS = {{"DOWN", "REST"}, {"STEEP", "FLAT"}, {"CLOSED", "OPEN"}};
    private static final String[] MIDDLE = {
            "half way between the floor and rest", "half way between its two stops", "half way open (~20 deg)"};

    private CalibratedServo[] servos;
    private int selected = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private String note = "";

    @Override
    public void init() {
        servos = new CalibratedServo[]{
                new FlowerRamp(hardwareMap).servo,
                new Hood(hardwareMap).servo,
                new Indexer(hardwareMap).servo};
        telemetry.addLine("SERVO CALIBRATION. Nothing moves until you press something after START.");
        telemetry.addLine("X = pick the servo, Back+A = centre it (part OFF), left stick = move, Y / A = save ends.");
    }

    @Override
    public void start() {
        loopTimer.reset();
        GamepadUtil.clearPresses(gamepad1, gamepad2);
    }

    @Override
    public void loop() {
        double seconds = loopTimer.seconds();
        loopTimer.reset();
        boolean back = gamepad1.back;
        boolean x = gamepad1.xWasPressed(), y = gamepad1.yWasPressed(), a = gamepad1.aWasPressed();
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();

        if (x) {
            selected = (selected + 1) % servos.length;
            note = "";
        }
        CalibratedServo s = servos[selected];

        if (back && a) {
            s.centre();
            note = "CENTRED: now fit the part " + MIDDLE[selected];
        } else if (!back) {
            if (y) {
                if (s.wasCommanded()) {
                    s.saveHereAsA();
                    note = "saved " + ENDS[selected][0];
                } else {
                    note = "move it first (Back+A or the stick)";
                }
            }
            if (a) {
                if (s.wasCommanded()) {
                    s.saveHereAsB();
                    note = "saved " + ENDS[selected][1];
                } else {
                    note = "move it first (Back+A or the stick)";
                }
            }
        }
        double stick = -gamepad1.left_stick_y;
        if (Math.abs(stick) > 0.08) {
            s.nudge(stick * Math.abs(stick), seconds);   // squared: fine control near centre
        }
        if (up) {
            if (s.isCalibrated()) s.goToA(); else note = "save both ends first";
        }
        if (down) {
            if (s.isCalibrated()) s.goToB(); else note = "save both ends first";
        }

        telemetry.addData("SERVO", "%s   (X = next)", NAMES[selected]);
        telemetry.addLine("Back+A centre (part off) | stick move | Y save " + ENDS[selected][0]
                + " | A save " + ENDS[selected][1] + " | d-pad up/down go to them");
        if (!note.isEmpty()) {
            telemetry.addLine(note);
        }
        for (CalibratedServo c : servos) {
            c.addCalibrationTelemetry(telemetry);
        }
    }
}
