package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.SavedNumbers;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Motor Finder, gamepad 1: finds out which motor is plugged into which port. Motor names in the configuration are NOT
 * used: both hubs only have to be in it (Configure Robot, New, Scan, Save).
 *
 * WHEELS OFF THE GROUND, TURRET STRAIGHT AHEAD, NO BALLS, HANDS CLEAR.
 *
 *   D-pad up / down ... choose the port
 *   A / B ............. one short pulse one way / the other way (the way it turns does not matter here)
 *   LB / RB ........... pulse power down / up, if nothing moves
 *   X / Y ............. write down what moved: next / previous name. Kept on the hub, so it is still there next time
 *
 * Each port only goes so far one way before it has to go back, so the turret cannot be driven into its hard stop:
 * if A does nothing more, press B.
 */
@TeleOp(name = "Motor Finder", group = "BIOBUZZ")
public class MotorFinder extends OpMode {

    private static final String[] NAMES = {"?", "front_left", "front_right", "back_left", "back_right",
            "intake", "transfer", "turret", "flywheel", "(nothing moved)"};
    private static final int CONTROL_HUB_ADDRESS = 173;
    private static final double PULSE_S = 0.3;
    /** Most net power x seconds one way. The turret turns about 640 deg/s at full power: 0.20 is under 130 deg. */
    private static final double MAX_NET = 0.20;

    private static class Port {
        DcMotorController controller;
        String hub;
        int number, name;
        double net = 0.0;
        String key;
    }

    private final List<Port> ports = new ArrayList<>();
    private final ElapsedTime timer = new ElapsedTime();
    private SavedNumbers saved;
    private int selected = 0;
    private double power = 0.20;
    private Port running = null;
    private String note = "";

    @Override
    public void init() {
        saved = new SavedNumbers("motor_finder.txt");
        for (Map.Entry<String, DcMotorController> e : hardwareMap.dcMotorController.entrySet()) {
            LynxModule module = hardwareMap.tryGet(LynxModule.class, e.getKey());
            if (module == null) {
                continue;
            }
            for (int i = 0; i < 4; i++) {
                Port p = new Port();
                p.controller = e.getValue();
                p.hub = module.getModuleAddress() == CONTROL_HUB_ADDRESS ? "CONTROL HUB" : "EXPANSION HUB";
                p.number = i;
                p.key = "hub" + module.getModuleAddress() + "_" + i;
                int name = (int) saved.get(p.key, 0.0);
                p.name = name >= 0 && name < NAMES.length ? name : 0;
                p.controller.setMotorMode(i, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                p.controller.setMotorZeroPowerBehavior(i, DcMotor.ZeroPowerBehavior.BRAKE);
                p.controller.setMotorPower(i, 0.0);
                ports.add(p);
            }
        }
        telemetry.addLine("WHEELS OFF THE GROUND, TURRET STRAIGHT AHEAD, HANDS CLEAR.");
        telemetry.addData("ports found", "%d%s", ports.size(),
                ports.size() < 8 ? "  (want 8: a hub is missing from the configuration)" : "");
    }

    @Override
    public void start() {
        gamepad1.aWasPressed();
        gamepad1.bWasPressed();
        gamepad1.xWasPressed();
        gamepad1.yWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.leftBumperWasPressed();
        gamepad1.rightBumperWasPressed();
    }

    @Override
    public void loop() {
        boolean a = gamepad1.aWasPressed(), b = gamepad1.bWasPressed();
        boolean x = gamepad1.xWasPressed(), y = gamepad1.yWasPressed();
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        if (gamepad1.leftBumperWasPressed()) power = Math.max(0.10, power - 0.05);
        if (gamepad1.rightBumperWasPressed()) power = Math.min(0.40, power + 0.05);

        if (ports.isEmpty()) {
            telemetry.addLine("No hubs found in the configuration.");
            return;
        }
        if (running != null && timer.seconds() >= PULSE_S) {
            running.controller.setMotorPower(running.number, 0.0);
            running = null;
        }
        if (running == null) {
            if (up) selected = (selected + ports.size() - 1) % ports.size();
            if (down) selected = (selected + 1) % ports.size();
            if (up || down) note = "";
        }
        Port p = ports.get(selected);
        if (running == null && a != b) {
            double signed = a ? power : -power;
            double net = p.net + signed * PULSE_S;
            if (Math.abs(net) > MAX_NET + 1e-6 && Math.abs(net) > Math.abs(p.net)) {
                note = "far enough that way: press " + (a ? "B" : "A");
            } else {
                note = "";
                p.net = net;
                running = p;
                timer.reset();
                p.controller.setMotorPower(p.number, signed);
            }
        }
        if (x || y) {
            p.name = (p.name + (x ? 1 : NAMES.length - 1)) % NAMES.length;
            saved.put(p.key, p.name);
            saved.save();
        }

        telemetry.addLine("d-pad = port | A / B = pulse | X / Y = name what moved | LB / RB = power");
        telemetry.addData("power", "%.2f  %s", power, running != null ? "PULSE" : note);
        for (int i = 0; i < ports.size(); i++) {
            Port q = ports.get(i);
            telemetry.addLine(String.format(Locale.US, "%s %s motor %d = %s   (encoder %d)", i == selected ? ">>>" : "   ",
                    q.hub, q.number, NAMES[q.name], q.controller.getMotorCurrentPosition(q.number)));
        }
    }

    @Override
    public void stop() {
        for (Port p : ports) {
            p.controller.setMotorPower(p.number, 0.0);
        }
    }
}
