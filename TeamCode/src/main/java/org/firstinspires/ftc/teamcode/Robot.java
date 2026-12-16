package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.ReadWriteFile;
import java.io.File;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/**
 * Everything on the BIOBUZZ robot in one place, so every OpMode (TeleOp now, autonomous later)
 * sets the hardware up the same way. Add new mechanisms here as they are built.
 */
public class Robot {

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Transfer transfer;
    public final FlowerRamp flowerRamp;
    public final Odometry odometry;
    public final Indexer indexer;
    public final Turret turret;
    public final Flywheel flywheel;
    public final Hood hood;
    /** Runs the whole shot: intake, transfer, indexer, flywheel and hood together. */
    public final Shooter shooter;
    /** Colour sensor at the top of the riser: sees ball 1, or a ball stuck above it after a shot. */
    public final RiserSensor riserSensor;
    /** Limelight: finds our HIVE and aims at it (see HiveTracker and ShotModel). */
    public final Vision vision;
    public final AutoAim autoAim;
    /** Keeps the robot from turning by itself while it strafes. */
    public final HeadingHold headingHold = new HeadingHold();

    private final List<LynxModule> hubs;
    private final VoltageSensor battery;

    /**
     * goBILDA Floodgate power switch current output: an "Analog Input" named "floodgate" in the
     * configuration. Optional: if it is not configured, the current line is simply left off.
     * The Floodgate (V2) puts out 0 .. 3.3 V for 0 .. 80 A.
     */
    public static final String FLOODGATE_NAME = "floodgate";
    public static final double FLOODGATE_AMPS_PER_VOLT = 80.0 / 3.3;
    private final AnalogInput floodgate;

    public Robot(HardwareMap hardwareMap) {
        // Read all of a hub's sensors in one go per loop instead of one request per value.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        battery = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next() : null;

        floodgate = hardwareMap.tryGet(AnalogInput.class, FLOODGATE_NAME);

        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        flowerRamp = new FlowerRamp(hardwareMap);
        odometry = new Odometry(hardwareMap);
        indexer = new Indexer(hardwareMap);
        turret = new Turret(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        hood = new Hood(hardwareMap);
        riserSensor = new RiserSensor(hardwareMap);
        shooter = new Shooter(intake, transfer, indexer, flywheel, hood, riserSensor);
        vision = new Vision(hardwareMap);
        autoAim = new AutoAim(odometry, turret, vision);
    }

    /** Below this the hub can brown out under load: swap the battery. */
    public static final double LOW_BATTERY_VOLTS = 11.5;
    private double volts = 12.0;

    /** Call FIRST in every loop: reads the odometry and the battery once, for everything that loop. */
    public void readSensors() {
        odometry.update();
        autoAim.readSensors();
        if (battery != null) {
            volts = battery.getVoltage();
        }
        flywheel.setBatteryVolts(volts);
    }

    /** Drive from raw stick values, holding the heading while the turn stick is let go (needs the odometry). */
    public void driveHolding(double forward, double strafe, double turn, boolean slow) {
        boolean moving = Math.abs(forward) > Drivetrain.DEADBAND || Math.abs(strafe) > Drivetrain.DEADBAND;
        boolean turning = Math.abs(turn) > Drivetrain.DEADBAND;
        double correction = headingHold.update(odometry.isReady(), odometry.getHeadingRadians(), moving, turning);
        drivetrain.drive(forward, strafe, turning ? turn : 0.0, slow, correction);
    }

    /** Call LAST in every loop, after every target is set: runs the turret PID and the flywheel PF. */
    public void update() {
        turret.update();
        flywheel.update();
    }

    public double getBatteryVolts() {
        return volts;
    }

    /** Stop everything that spins. The servos (ramp, hood, indexer) keep holding wherever they are. */
    public void stop() {
        vision.stop();
        shooter.stop();
        drivetrain.stop();
        intake.stop();
        transfer.stop();
        flywheel.stop();
        turret.stop();
    }

    public void addTelemetry(Telemetry telemetry) {
        autoAim.addTelemetry(telemetry);
        headingHold.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        riserSensor.addTelemetry(telemetry);
        drivetrain.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        transfer.addTelemetry(telemetry);
        indexer.addTelemetry(telemetry);
        flywheel.addTelemetry(telemetry);
        hood.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
        flowerRamp.addTelemetry(telemetry);
        odometry.addTelemetry(telemetry);
        if (battery != null) {
            telemetry.addData("battery", "%.1f V%s", volts, volts < LOW_BATTERY_VOLTS ? "  LOW: swap the battery" : "");
        }
        if (floodgate != null) {
            telemetry.addData("current", "%.1f A", floodgate.getVoltage() * FLOODGATE_AMPS_PER_VOLT);
        }
    }

    // ====================================================================================================

    /**
     * Four-motor mecanum drivetrain, robot-centric.
     *
     * Configuration names are the same ones the team's earlier code used:
     * "front_left", "front_right", "back_left", "back_right".
     */
    public static class Drivetrain {

        // ---- configuration names ----
        public static final String FRONT_LEFT_NAME  = "front_left";
        public static final String FRONT_RIGHT_NAME = "front_right";
        public static final String BACK_LEFT_NAME   = "back_left";
        public static final String BACK_RIGHT_NAME  = "back_right";

        // ---- tuning ----
        /** Flip one of these if that wheel turns backwards when the robot is told to drive forward. */
        public static final DcMotorSimple.Direction FRONT_LEFT_DIR  = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction BACK_LEFT_DIR   = DcMotorSimple.Direction.REVERSE;
        public static final DcMotorSimple.Direction FRONT_RIGHT_DIR = DcMotorSimple.Direction.FORWARD;
        public static final DcMotorSimple.Direction BACK_RIGHT_DIR  = DcMotorSimple.Direction.FORWARD;

        /** Sticks closer to centre than this are treated as zero. */
        public static final double DEADBAND = 0.05;
        /** Mecanum wheels strafe a little slower than they drive; this evens the two out. */
        public static final double STRAFE_SCALE = 1.1;
        /** Power multiplier in slow mode. */
        public static final double SLOW_SCALE = 0.35;
        /** Turning is usually too twitchy at full scale. */
        public static final double TURN_SCALE = 0.8;

        private final DcMotorEx frontLeft, frontRight, backLeft, backRight;
        private double lastForward, lastStrafe, lastTurn;
        private boolean lastSlow;

        public Drivetrain(HardwareMap hardwareMap) {
            frontLeft  = hardwareMap.get(DcMotorEx.class, FRONT_LEFT_NAME);
            frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT_NAME);
            backLeft   = hardwareMap.get(DcMotorEx.class, BACK_LEFT_NAME);
            backRight  = hardwareMap.get(DcMotorEx.class, BACK_RIGHT_NAME);

            frontLeft.setDirection(FRONT_LEFT_DIR);
            backLeft.setDirection(BACK_LEFT_DIR);
            frontRight.setDirection(FRONT_RIGHT_DIR);
            backRight.setDirection(BACK_RIGHT_DIR);

            for (DcMotorEx motor : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motor.setPower(0);
            }
        }

        /**
         * Drive from raw stick values.
         *
         * @param forward +1 = full speed forward
         * @param strafe  +1 = full speed to the right
         * @param turn    +1 = full speed clockwise
         * @param slow    true = precision mode
         */
        public void drive(double forward, double strafe, double turn, boolean slow) {
            drive(forward, strafe, turn, slow, 0.0);
        }

        /** For the autonomous: powers straight to the wheels, no stick shaping (+ forward, + right, + clockwise). */
        public void driveRaw(double forward, double strafe, double turn) {
            strafe *= STRAFE_SCALE;
            double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
            frontLeft.setPower((forward + strafe + turn) / denominator);
            backLeft.setPower((forward - strafe + turn) / denominator);
            frontRight.setPower((forward - strafe - turn) / denominator);
            backRight.setPower((forward + strafe - turn) / denominator);
            lastForward = forward;
            lastStrafe = strafe;
            lastTurn = turn;
            lastSlow = false;
        }

        /** The same, plus a turn correction (power, + = clockwise) from HeadingHold. */
        public void drive(double forward, double strafe, double turn, boolean slow, double turnCorrection) {
            forward = shape(forward);
            strafe  = shape(strafe) * STRAFE_SCALE;
            turn    = shape(turn) * TURN_SCALE + turnCorrection;

            // If the mix asks any wheel for more than full power, scale all four down together
            // so the robot still moves in the direction that was asked for.
            double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
            double scale = slow ? SLOW_SCALE : 1.0;

            frontLeft.setPower((forward + strafe + turn) / denominator * scale);
            backLeft.setPower((forward - strafe + turn) / denominator * scale);
            frontRight.setPower((forward - strafe - turn) / denominator * scale);
            backRight.setPower((forward + strafe - turn) / denominator * scale);

            lastForward = forward;
            lastStrafe = strafe;
            lastTurn = turn;
            lastSlow = slow;
        }

        public void stop() {
            frontLeft.setPower(0);
            frontRight.setPower(0);
            backLeft.setPower(0);
            backRight.setPower(0);
        }

        public void addTelemetry(Telemetry telemetry) {
            telemetry.addData("drive", "%s  fwd %.2f  strafe %.2f  turn %.2f",
                    lastSlow ? "SLOW" : "full", lastForward, lastStrafe, lastTurn);
        }

        /** Deadband, then square the input (keeping its sign) for finer control near the centre. */
        private static double shape(double value) {
            if (Math.abs(value) < DEADBAND) {
                return 0.0;
            }
            return Math.copySign(value * value, value);
        }
    }

    // ====================================================================================================

    /**
     * Heading hold: while the robot drives or strafes and the turn stick is let go, the Pinpoint's heading is kept where
     * it was. It takes out the turning that uneven weight or wheel grip causes when strafing.
     *
     * If the correction makes things WORSE (heading running away, e.g. the Pinpoint mounted upside down), it lets go,
     * and after doing that MAX_RUNAWAYS times it switches itself off until the OpMode is restarted.
     */
    public static class HeadingHold {

        /** Turn power per degree of error (D per degree/second, I per degree-second). */
        public static final double KP = 0.030, KI = 0.040, KD = 0.0020;
        public static final double MAX_CORRECTION = 0.35;
        /** After the turn stick is let go, wait this long for the turn to die out before taking the heading. */
        public static final double SETTLE_S = 0.25;
        public static final double RUNAWAY_DEG = 20.0;
        public static final int MAX_RUNAWAYS = 3;

        private final PIDController pid = new PIDController(KP, KI, KD);
        private final ElapsedTime settle = new ElapsedTime();
        private boolean enabled = true, holding = false;
        private double target = 0.0, error = 0.0;
        private int runaways = 0;

        public void toggle() {
            enabled = !enabled;
            runaways = 0;
            holding = false;
        }

        /** @return turn power to add, + = clockwise */
        public double update(boolean headingOk, double heading, boolean moving, boolean turning) {
            if (turning) {
                settle.reset();
            }
            if (!enabled || !headingOk || Double.isNaN(heading) || runaways >= MAX_RUNAWAYS
                    || turning || !moving || settle.seconds() < SETTLE_S) {
                holding = false;
                return 0.0;
            }
            if (!holding) {
                holding = true;
                target = heading;
                pid.reset();
                pid.setIntegralLimit(0.25);
            }
            error = Math.toDegrees(HiveTracker.wrap(target - heading));   // + = needs to turn counter-clockwise
            if (Math.abs(error) > RUNAWAY_DEG) {
                runaways++;
                holding = false;
                settle.reset();
                return 0.0;
            }
            return Range.clip(-pid.calculate(error, 0.0), -MAX_CORRECTION, MAX_CORRECTION);
        }

        public void addTelemetry(Telemetry telemetry) {
            telemetry.addData("heading hold", runaways >= MAX_RUNAWAYS ? "SWITCHED OFF: it made the turning worse"
                    : !enabled ? "off" : holding ? String.format(Locale.US, "holding, error %.1f deg", error) : "ready");
        }
    }

    // ====================================================================================================

    /** Front intake roller: one motor, configuration name "intake". */
    public static class Intake {

        public static final String MOTOR_NAME = "intake";

        /** Flip if a positive power spits balls out instead of pulling them in. */
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;   // flipped 2026-11-24: right trigger was pushing balls out
        /** Highest power the intake is ever given, in either direction. */
        public static final double MAX_POWER = 1.0;

        private final DcMotorEx motor;
        private double lastPower;

        public Intake(HardwareMap hardwareMap) {
            motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
            motor.setDirection(DIRECTION);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0);
        }

        /** @param power +1 = full speed in, -1 = full speed out */
        public void setPower(double power) {
            lastPower = Range.clip(power, -1.0, 1.0) * MAX_POWER;
            motor.setPower(lastPower);
        }

        public void stop() {
            setPower(0);
        }

        public void addTelemetry(Telemetry telemetry) {
            String state = lastPower > 0.02 ? "IN" : lastPower < -0.02 ? "OUT" : "off";
            telemetry.addData("intake", "%s  %.2f", state, lastPower);
        }
    }

    // ====================================================================================================

    /**
     * Transfer: one motor driving the three roller shafts that carry balls from the intake up to the turret.
     * Configuration name "transfer" (Expansion Hub, motor port 1).
     *
     * Optional: if "transfer" is not in the configuration yet, everything here does nothing and the rest of
     * the robot still runs.
     */
    public static class Transfer {

        public static final String MOTOR_NAME = "transfer";

        /** Flip if "up" sends balls back down toward the intake. */
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;   // flipped 2026-11-27: X was running it backwards
        /** Power used when carrying balls up. */
        public static final double UP_POWER = 1.0;
        /** Power used when backing balls out to clear a jam. */
        public static final double REVERSE_POWER = 0.6;

        private final DcMotorEx motor;
        private double lastPower;

        public Transfer(HardwareMap hardwareMap) {
            motor = hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAME);
            if (motor != null) {
                motor.setDirection(DIRECTION);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                // BRAKE: balls stay where they are in the lane when the transfer stops
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motor.setPower(0);
            }
        }

        public boolean isPresent() {
            return motor != null;
        }

        /** Carry balls up toward the turret. */
        public void up() {
            setPower(UP_POWER);
        }

        /** Back balls down toward the intake. */
        public void reverse() {
            setPower(-REVERSE_POWER);
        }

        public void stop() {
            setPower(0);
        }

        /** @param power +1 = full speed up, -1 = full speed back down */
        public void setPower(double power) {
            lastPower = Range.clip(power, -1.0, 1.0);
            if (motor != null) {
                motor.setPower(lastPower);
            }
        }

        public void addTelemetry(Telemetry telemetry) {
            if (motor == null) {
                telemetry.addData("transfer", "not in the configuration (name it \"%s\")", MOTOR_NAME);
                return;
            }
            String state = lastPower > 0.02 ? "UP" : lastPower < -0.02 ? "REVERSE" : "off";
            telemetry.addData("transfer", "%s  %.2f", state, lastPower);
        }
    }

    // ====================================================================================================

    /**
     * goBILDA Pinpoint odometry computer on I2C bus 0, configuration name "odom".
     * (In the configuration, add it as "goBILDA Pinpoint Odometry Computer".)
     *
     * In TeleOp it only shows the robot's position and heading on the Driver Station (driving is
     * robot-centric). The heading comes from the Pinpoint's own IMU, so it reads correctly even before
     * the pod numbers below are measured. Position is only right once they are.
     *
     * If no device called "odom" is in the configuration, this class does nothing and the robot still drives.
     */
    public static class Odometry {

        public static final String DEVICE_NAME = "odom";

        // ---- pod geometry, taken from the robot's CAD (Beautiful Buns Base, 05_electronics) ----
        /** goBILDA 4-bar odometry pods (3110-0001-0002). */
        public static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
        /**
         * Pod wheel positions from the centre of the robot (midway between the four drive wheels), in
         * millimetres, Pinpoint convention:
         * X_POD_OFFSET = how far LEFT of centre the forward-rolling (X) pod's wheel is: 64.0 mm left;
         * Y_POD_OFFSET = how far FORWARD of centre the sideways-rolling (Y) pod's wheel is: 165.2 mm BEHIND,
         * so it is negative. If the pods are ever moved, change these.
         */
        public static final double X_POD_OFFSET_MM = 64.0;
        public static final double Y_POD_OFFSET_MM = -165.2;
        /**
         * Pod directions: push the robot forward by hand and x must go UP; push it to the left and y must go UP.
         * These are only the DEFAULTS: the "Calibration" TeleOp flips them with a button and saves the result on the
         * hub (odometry_setup.txt), which wins over these.
         * 2026-12-05: the sideways (Y) pod was counting backwards (the auto drove left, the odometry said right, so it
         * kept going into the wall), so it defaults to REVERSED now.
         */
        public static final boolean X_REVERSED_DEFAULT = false;
        public static final boolean Y_REVERSED_DEFAULT = true;

        private final GoBildaPinpointDriver pinpoint;   // null when "odom" is not configured
        private final SavedNumbers saved = new SavedNumbers("odometry_setup.txt");
        private boolean xReversed, yReversed;

        public Odometry(HardwareMap hardwareMap) {
            xReversed = saved.get("x_reversed", X_REVERSED_DEFAULT ? 1.0 : 0.0) > 0.5;
            yReversed = saved.get("y_reversed", Y_REVERSED_DEFAULT ? 1.0 : 0.0) > 0.5;
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, DEVICE_NAME);
            if (pinpoint == null) {
                return;
            }
            pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(POD_TYPE);
            applyDirections();
            // Zeroes position and recalibrates the IMU (takes about a quarter of a second).
            // THE ROBOT MUST BE STILL when INIT is pressed.
            pinpoint.resetPosAndIMU();
        }

        private void applyDirections() {
            pinpoint.setEncoderDirections(
                    xReversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    yReversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        }

        public boolean isXReversed() {
            return xReversed;
        }

        public boolean isYReversed() {
            return yReversed;
        }

        /** Flip a pod's direction, save it on the hub (every OpMode uses it from now on) and zero the position. */
        public void setReversed(boolean x, boolean y) {
            xReversed = x;
            yReversed = y;
            saved.put("x_reversed", x ? 1.0 : 0.0);
            saved.put("y_reversed", y ? 1.0 : 0.0);
            saved.save();
            if (pinpoint != null) {
                applyDirections();
                pinpoint.setPosition(new Pose2D(DistanceUnit.METER, 0.0, 0.0, AngleUnit.RADIANS, 0.0));
            }
        }

        /** Set the position and heading (metres, radians), e.g. back to where the auto ended. */
        public void setPose(double x, double y, double heading) {
            if (pinpoint != null) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.METER, x, y, AngleUnit.RADIANS, heading));
            }
        }

        /** Position back to 0, 0, heading 0 (the robot must be still: the IMU recalibrates). */
        public void zero() {
            if (pinpoint != null) {
                pinpoint.resetPosAndIMU();
            }
        }

        /** True when an "odom" device was found in the configuration. */
        public boolean isPresent() {
            return pinpoint != null;
        }

        /** True when the Pinpoint reports it is ready (not calibrating, no pod or IMU fault). */
        public boolean isReady() {
            return pinpoint != null && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        }

        /** Call once per loop, before reading anything. */
        public void update() {
            if (pinpoint != null) {
                pinpoint.update();
            }
        }

        /** Heading in radians, counter-clockwise positive, 0 = the way the robot faced at the last reset. */
        public double getHeadingRadians() {
            return pinpoint == null ? 0.0 : pinpoint.getHeading(AngleUnit.RADIANS);
        }

        /** How fast the robot is turning, radians per second, counter-clockwise positive (the Pinpoint's own gyro). */
        public double getTurnRate() {
            return pinpoint == null ? 0.0 : pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        }

        /** Position, metres: x forward, y left of where the robot was at the last reset. */
        public double getX() {
            return pinpoint == null ? 0.0 : pinpoint.getPosX(DistanceUnit.METER);
        }

        public double getY() {
            return pinpoint == null ? 0.0 : pinpoint.getPosY(DistanceUnit.METER);
        }

        public void addTelemetry(Telemetry telemetry) {
            if (pinpoint == null) {
                telemetry.addData("odom", "not in the configuration");
                return;
            }
            telemetry.addData("odom", "%s  x %.1f in  y %.1f in  heading %.0f deg",
                    pinpoint.getDeviceStatus(),
                    pinpoint.getPosX(DistanceUnit.INCH),
                    pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.DEGREES));
        }
    }

    // ====================================================================================================

    /**
     * Flower ramp: one goBILDA 300 deg torque servo, geared 30:45 to the ramp (the ramp's 115 deg are 172.5 deg
     * of the servo). Configuration name "flower_ramp".
     *
     * Two positions, set ON THE ROBOT and saved on the Control Hub (TeleOp: Back + A / Back + Y, or "Servo Calibration"):
     *   DOWN ... on the floor, ready to go into the flower
     *   REST ... up, above the intake but not touching the transfer (where it rides while driving)
     * Positions saved by the older code (flower_ramp_positions.txt) are picked up automatically.
     * Until both are saved the ramp does not move to DOWN / REST. Nothing moves on INIT.
     */
    public static class FlowerRamp {

        public static final String SERVO_NAME = "flower_ramp";
        public static final double SERVO_TRAVEL_DEG = 172.5;
        private static final String OLD_FILE = "flower_ramp_positions.txt";   // "down rest last", from the 2026-11-24 code

        public final CalibratedServo servo;
        private String lastAction = "";
        /** Where the driver last put it (DOWN or REST), kept on the hub so it can be held there again after a restart. */
        private final SavedNumbers lastPlace = new SavedNumbers("flower_ramp_state.txt");

        public FlowerRamp(HardwareMap hardwareMap) {
            servo = new CalibratedServo(hardwareMap, SERVO_NAME, "DOWN", "REST", SERVO_TRAVEL_DEG);
            if (!servo.isCalibrated()) {
                importOldPositions();
            }
        }

        /** Lower the ramp to the floor, ready to go into the flower. */
        public void down() {
            servo.goToA();
            lastAction = "DOWN";
            remember(0.0);
        }

        /** Raise the ramp to its resting position above the intake. */
        public void rest() {
            servo.goToB();
            lastAction = "REST";
            remember(1.0);
        }

        /**
         * 2026-12-05, checked on the robot: the end saved as "DOWN" is physically the UP one (the "REST" end is down).
         * Set this false if the two ends are ever calibrated again the other way round.
         */
        public static final boolean UP_IS_A = true;

        /** The ramp physically UP (the autonomous starts with it here). */
        public void up() {
            if (UP_IS_A) {
                servo.goToA();
                remember(0.0);
            } else {
                servo.goToB();
                remember(1.0);
            }
            lastAction = "UP";
        }

        /**
         * Call at START. A servo has no power until it is given a position, so between OpModes the ramp hangs loose and
         * sinks. This powers it again at the place the driver last put it (REST if never), so it holds there. It does not
         * choose a new place.
         */
        public void hold() {
            if (!servo.isCalibrated()) return;
            if (lastPlace.get("rest", 1.0) > 0.5) {
                servo.goToB();
                lastAction = "REST";
            } else {
                servo.goToA();
                lastAction = "DOWN";
            }
        }

        private void remember(double rest) {
            if (lastPlace.get("rest", -1.0) != rest) {
                lastPlace.put("rest", rest);
                lastPlace.save();
            }
        }

        /** One button: DOWN if it is up (or has not moved yet), REST if it is down. */
        public void toggle() {
            if ("UP".equals(lastAction)) {
                if (UP_IS_A) rest(); else down();   // from up(): go to the other end
            } else if ("DOWN".equals(lastAction)) {
                rest();
            } else {
                down();
            }
        }

        /** Move the ramp slowly by hand (Back + d-pad in the TeleOp), to find a position. */
        public void nudge(double direction, double seconds) {
            servo.nudge(direction * 0.3, seconds);
            lastAction = "nudging";
        }

        public void saveCurrentAsDown() {
            servo.saveHereAsA();
            lastAction = "saved as DOWN";
        }

        public void saveCurrentAsRest() {
            servo.saveHereAsB();
            lastAction = "saved as REST";
        }

        public void addTelemetry(Telemetry telemetry) {
            servo.addTelemetry(telemetry, lastAction);
        }

        private void importOldPositions() {
            try {
                File file = AppUtil.getInstance().getSettingsFile(OLD_FILE);
                if (!file.exists()) {
                    return;
                }
                String[] parts = ReadWriteFile.readFile(file).trim().split("\\s+");
                double down = Double.parseDouble(parts[0]);
                double rest = Double.parseDouble(parts[1]);
                if (down >= 0.0 && down <= 1.0 && rest >= 0.0 && rest <= 1.0) {
                    servo.importEnds(down, rest);
                }
            } catch (RuntimeException e) {
                // unreadable: the ramp just needs saving again
            }
        }
    }

    // ====================================================================================================

    /**
     * Indexer: the flat paddle under the Pollinator deck on a goBILDA 300 deg torque servo, spline up, direct drive.
     * Configuration name "indexer".
     *
     * CLOSED: the paddle lies over ball 1 and holds the queue (the Geckos just slip on the held balls).
     * OPEN: swung about 43 deg out of the riser, so the transfer throws the balls up into the shooter.
     * Both are calibrated on the robot ("Servo Calibration"); until then the paddle does not move.
     */
    public static class Indexer {

        public static final String SERVO_NAME = "indexer";
        public static final double SERVO_TRAVEL_DEG = 43.0;

        public final CalibratedServo servo;
        private boolean isOpen = false;

        public Indexer(HardwareMap hardwareMap) {
            servo = new CalibratedServo(hardwareMap, SERVO_NAME, "CLOSED", "OPEN", SERVO_TRAVEL_DEG);
        }

        public boolean isPresent() {
            return servo.isPresent();
        }

        public boolean isCalibrated() {
            return servo.isCalibrated();
        }

        public void open() {
            servo.goToB();
            isOpen = true;
        }

        public void close() {
            servo.goToA();
            isOpen = false;
        }

        public boolean isOpen() {
            return isOpen;
        }

        public void addTelemetry(Telemetry telemetry) {
            servo.addTelemetry(telemetry, isOpen ? "OPEN" : "closed");
        }
    }

    // ====================================================================================================

    /**
     * Shooter hood: goBILDA 5-TURN servo (about 1800 deg over the same 500 .. 2500 us signal) on the left side plate,
     * 24 T herringbone pinion on the sector printed into the moving hood (6.04 : 1, so the hood's 28 deg are 169 deg of the
     * servo, under a tenth of its range: a small change in position is a big change of hood angle). Configuration name "hood".
     *
     * Hood angle in degrees, as in the CAD: STEEP_DEG (4) = ball leaves at 86 deg (close shots);
     * FLAT_DEG (32) = ball leaves at 58 deg (long shots). Both ends have hard stops; the two ends are calibrated
     * just off those stops ("Servo Calibration"), and the hood is never sent past them.
     */
    public static class Hood {

        public static final String SERVO_NAME = "hood";
        public static final double STEEP_DEG = 4.0, FLAT_DEG = 32.0;
        public static final double SERVO_TRAVEL_DEG = 169.0;
        /** 5-turn servo: degrees over the full 0 .. 1 position range. */
        public static final double SERVO_RANGE_DEG = 1800.0;

        public final CalibratedServo servo;

        public Hood(HardwareMap hardwareMap) {
            servo = new CalibratedServo(hardwareMap, SERVO_NAME, "STEEP", "FLAT", SERVO_TRAVEL_DEG, SERVO_RANGE_DEG);
        }

        public boolean isPresent() {
            return servo.isPresent();
        }

        /** Set the hood angle (degrees, STEEP_DEG .. FLAT_DEG). Does nothing until calibrated. */
        /** The hood is never sent closer than this to either calibrated end, so it cannot be driven into a stop. */
        public static final double END_MARGIN_DEG = 0.5;
        public static final double MIN_DEG = STEEP_DEG + END_MARGIN_DEG, MAX_DEG = FLAT_DEG - END_MARGIN_DEG;

        public void setAngle(double deg) {
            servo.goToFraction((Range.clip(deg, MIN_DEG, MAX_DEG) - STEEP_DEG) / (FLAT_DEG - STEEP_DEG));
        }

        public double getAngle() {
            return STEEP_DEG + servo.getFraction() * (FLAT_DEG - STEEP_DEG);
        }

        public void addTelemetry(Telemetry telemetry) {
            servo.addTelemetry(telemetry, String.format(java.util.Locale.US, "%.1f deg", getAngle()));
        }
    }

    // ====================================================================================================

    /**
     * Turret: 435 rpm Yellow Jacket (5203-2402-0014) under the Pollinator deck, 20 T printed pinion on the
     * 84 T ring under the turret plate (4.2 : 1). Configuration name "turret".
     *
     * Position is held by our own PID (PIDController), on degrees read from the motor's encoder.
     * Angles in degrees, 0 = shooting straight ahead, POSITIVE = counter-clockwise from above (to the robot's left),
     * the same way the odometry heading counts.
     *
     * THE TURRET MUST POINT STRAIGHT AHEAD WHEN INIT IS PRESSED: that is where the encoder is zeroed.
     *
     * Protection for the printed pinion and ring:
     *   - soft limits MIN_DEG .. MAX_DEG, well inside the hard stop (about -174 / +164 deg);
     *   - the power toward a limit is cut back as the turret gets near it, so it never arrives at full speed;
     *   - if it pushes hard and does not move (blocked, or on the stop), the power is cut until the target moves.
     *
     * Optional: if "turret" is not in the configuration, everything here does nothing.
     */
    public static class Turret {

        public static final String MOTOR_NAME = "turret";

        /** Flip if a positive angle turns the turret clockwise (to the right) instead of to the left. */
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

        /** 435 rpm Yellow Jacket: 384.5 counts per motor revolution; 84 / 20 gear ring. */
        public static final double TICKS_PER_DEG = 384.5 * (84.0 / 20.0) / 360.0;

        /** Soft limits, degrees: 14 deg short of the hard stop on the + side, 9 on the - side. */
        public static final double MIN_DEG = -165.0, MAX_DEG = 150.0;
        /** Near a limit, the most power toward it is this much per degree still to go (0.03 = 0.3 power at 10 deg). */
        public static final double LIMIT_SLOWDOWN = 0.03;

        // ---- PID, error in DEGREES -> motor power ----
        /** Starting gains: 0.02 = full power when 50 deg off. Tune with Shooter Setup (it shows the error). */
        public static final double KP = 0.016, KI = 0.002, KD = 0.0012;   // 2026-12-02: softer, it overshot and jerked
        /** Small push that just overcomes friction, added in the direction of the error. */
        public static final double KS = 0.04;
        /** Power per degree/second of a MOVING target (435 rpm / 4.2 = about 620 deg/s at full power), so tracking does not lag. */
        public static final double KV = 1.0 / 620.0;
        /** Closer than this, the motor is left off (stops buzzing on the backlash). */
        public static final double TOLERANCE_DEG = 0.5;
        public static final double MAX_POWER = 0.9;

        // ---- stall protection ----
        public static final double STALL_POWER = 0.4, STALL_SPEED_DEG_S = 5.0, STALL_TIME = 0.5;
        /** After a stall, try again this long later even if the target has not moved. */
        public static final double STALL_RETRY_S = 1.0;

        private final DcMotorEx motor;
        private final PIDController pid = new PIDController(KP, KI, KD);
        private final ElapsedTime stallTimer = new ElapsedTime();
        private final ElapsedTime speedTimer = new ElapsedTime();
        private final ElapsedTime stalledFor = new ElapsedTime();
        private double targetDeg = 0.0;
        private double angleDeg = 0.0, lastAngleDeg = 0.0, speedDegS = 0.0;
        private double lastPower = 0.0;
        private double targetSpeed = 0.0;   // deg/s the target itself is moving, 0 = standing still
        private boolean enabled = false;
        private boolean stalled = false;
        private double stalledTarget = 0.0;

        public Turret(HardwareMap hardwareMap) {
            motor = hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAME);
            if (motor != null) {
                motor.setDirection(DIRECTION);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                // our PID sets the power; the encoder is still counted in this mode
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setPower(0);
            }
        }

        public boolean isPresent() {
            return motor != null;
        }

        /** Start holding the target. Call at START (nothing moves on INIT). */
        public void enable() {
            enabled = true;
            pid.reset();
            speedTimer.reset();
            stallTimer.reset();
        }

        /** Aim at an angle (degrees, CCW positive); clipped to the soft limits. */
        public void setTargetDeg(double deg) {
            targetDeg = Range.clip(deg, MIN_DEG, MAX_DEG);
        }

        /**
         * Aim at a direction that may be given as any angle (e.g. from the heading lock). Of deg, deg + 360 and deg - 360,
         * picks the one inside the soft limits closest to where the turret is now, so it only swings round the other
         * way when that is really reachable. If none is inside, it waits at the nearer limit.
         */
        public void setTargetDirection(double deg) {
            targetDeg = chooseDirection(deg);
        }

        /** The angle setTargetDirection would aim at, without aiming. */
        public double chooseDirection(double deg) {
            double best = Double.NaN;
            for (double c : new double[]{deg, deg + 360.0, deg - 360.0}) {
                if (c >= MIN_DEG && c <= MAX_DEG && (Double.isNaN(best) || Math.abs(c - angleDeg) < Math.abs(best - angleDeg))) {
                    best = c;
                }
            }
            if (Double.isNaN(best)) {
                double w = wrap(deg);
                best = Math.abs(w - MAX_DEG) < Math.abs(w - MIN_DEG) ? MAX_DEG : MIN_DEG;
                // stay on the side we are already on rather than swinging across to the other limit
                if (angleDeg > 0 && best == MIN_DEG) best = MAX_DEG;
                if (angleDeg < 0 && best == MAX_DEG) best = MIN_DEG;
            }
            return best;
        }

        /** How fast the target is moving, deg/s (auto-aim while driving). Set every loop; 0 for a fixed target. */
        public void setTargetSpeed(double degPerSecond) {
            targetSpeed = Range.clip(degPerSecond, -300.0, 300.0);
        }

        public double getTargetDeg() {
            return targetDeg;
        }

        public double getAngleDeg() {
            return angleDeg;
        }

        /** True when the target is sitting on a soft limit (asked for more than the turret can turn). */
        public boolean atLimit() {
            return targetDeg <= MIN_DEG || targetDeg >= MAX_DEG;
        }

        /** Call once per loop: reads the encoder and runs the PID. */
        public void update() {
            if (motor == null) {
                return;
            }
            angleDeg = motor.getCurrentPosition() / TICKS_PER_DEG;
            double dt = speedTimer.seconds();
            speedTimer.reset();
            if (dt > 0) {
                speedDegS = (angleDeg - lastAngleDeg) / dt;
            }
            lastAngleDeg = angleDeg;
            if (!enabled) {
                return;
            }

            if (stalled && (Math.abs(targetDeg - stalledTarget) > 2.0 || stalledFor.seconds() > STALL_RETRY_S)) {
                stalled = false;       // a new target, or waited long enough: try again
                stallTimer.reset();
                pid.reset();
            }

            double error = targetDeg - angleDeg;
            double power;
            boolean moving = Math.abs(targetSpeed) > 3.0;
            if (stalled || (!moving && Math.abs(error) < TOLERANCE_DEG)) {
                power = 0.0;
                pid.reset();
            } else {
                double push = Math.copySign(KS, Math.abs(error) < TOLERANCE_DEG ? targetSpeed : error);
                power = pid.calculate(targetDeg, angleDeg) + push + (moving ? KV * targetSpeed : 0.0);
            }
            power = Range.clip(power, -MAX_POWER, MAX_POWER);

            // slow down near the soft limits, and never push further out past one
            if (power > 0) {
                power = Math.min(power, Math.max(0.0, LIMIT_SLOWDOWN * (MAX_DEG - angleDeg)) + KS);
                if (angleDeg >= MAX_DEG) power = 0.0;
            } else if (power < 0) {
                power = Math.max(power, -(Math.max(0.0, LIMIT_SLOWDOWN * (angleDeg - MIN_DEG)) + KS));
                if (angleDeg <= MIN_DEG) power = 0.0;
            }

            // stall: pushing hard but not moving
            if (Math.abs(power) > STALL_POWER && Math.abs(speedDegS) < STALL_SPEED_DEG_S) {
                if (stallTimer.seconds() > STALL_TIME) {
                    stalled = true;
                    stalledFor.reset();
                    stalledTarget = targetDeg;
                    power = 0.0;
                }
            } else {
                stallTimer.reset();
            }

            lastPower = power;
            motor.setPower(lastPower);
        }

        public void stop() {
            enabled = false;
            lastPower = 0.0;
            if (motor != null) {
                motor.setPower(0);
            }
        }

        public void addTelemetry(Telemetry telemetry) {
            if (motor == null) {
                telemetry.addData("turret", "not in the configuration (name it \"%s\")", MOTOR_NAME);
                return;
            }
            telemetry.addData("turret", "%.1f deg  target %.1f  error %.1f  power %.2f%s%s",
                    angleDeg, targetDeg, targetDeg - angleDeg, lastPower,
                    atLimit() ? "  AT LIMIT" : "", stalled ? "  STALLED (retrying)" : "");
        }

        private static double wrap(double deg) {
            while (deg > 180.0) deg -= 360.0;
            while (deg < -180.0) deg += 360.0;
            return deg;
        }
    }

    // ====================================================================================================

    /**
     * Shooter flywheel: 6000 rpm Yellow Jacket (5203-2402-0001), 1:1 to the Rhino wheel on an HTD5 belt.
     * Configuration name "flywheel".
     *
     * Speed is held by our own PF controller: F = feed-forward (the power that roughly gives this rpm, corrected
     * for battery voltage), P = extra power in proportion to the rpm error, which recovers the speed after a shot.
     *
     * Optional: if "flywheel" is not in the configuration, everything here does nothing.
     */
    public static class Flywheel {

        public static final String MOTOR_NAME = "flywheel";

        /** Flip if the wheel spins the wrong way (the ball should be thrown UP over the wheel, along the hood). */
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;   // flipped 2026-11-29: spun the wrong way on the robot

        /**
         * +1 or -1: the encoder counts against the motor on this robot (2026-11-29: right way round it read -1029 rpm),
         * so the speed reading is flipped here. If the motor is ever rewired and actual goes negative again, set this back to +1.
         */
        public static final double ENCODER_SIGN = 1.0;   // 2026-12-15: +1 reads positive on the robot now (-1 read -3171 rpm = encoder fault, no speed control)

        /** Encoder counts per wheel revolution: 28 at the 6000 rpm motor's shaft, belt 1:1. */
        public static final double TICKS_PER_REV = 28.0;

        /** Shooting is allowed once the wheel is within this many rpm of the target. */
        public static final double AT_SPEED_RPM = 50.0;

        /** Encoder fault: this much power for this long with the wheel reading under FAULT_RPM = the encoder is not being read. */
        public static final double FAULT_POWER = 0.5, FAULT_TIME = 1.0, FAULT_RPM = 200.0;

        /**
         * Gentle on the hardware and the battery: power may rise at most this much per second (0 -> full in 0.6 s),
         * so the belt is not yanked and the current spike does not brown the hub out. Slowing down is never driven:
         * the wheel coasts (FLOAT).
         */
        public static final double MAX_POWER_RISE_PER_S = 1.6;

        // ---- control, rpm -> motor power ----
        /**
         * F, feed-forward, at 12 V: power = FF_KS + FF_KV * rpm. MEASURED on the robot by Shooter Setup (Y = auto-tune)
         * and saved on the Control Hub; these are only the starting guesses (a free 6000 rpm motor, ~5,800 rpm at full power).
         */
        public static final double DEFAULT_FF_KS = 0.0, DEFAULT_FF_KV = 1.0 / 5800.0;
        public static final double NOMINAL_VOLTS = 12.0;
        /** P on the rpm error: 0.0008 = +0.08 power when 100 rpm slow. Raise it if the wheel recovers slowly after a shot, lower it if the speed hunts. */
        public static final double KP = 0.003;   // 2026-12-04: doubled (was 0.0015) so the wheel gets back to speed between balls
        /** The power rise limit (protects the drive at spin-up) only applies below this share of the target speed. */
        public static final double RISE_LIMIT_BELOW = 0.8;
        /** Recovery timer: a drop of more than DIP_RPM is a ball; recovered once back within AT_SPEED_RPM. */
        public static final double DIP_RPM = 100.0;
        /**
         * Boost (on while the shooter is feeding): full power whenever the wheel is more than BOOST_RPM slow, instead of
         * FF + KP * error (only +0.15 power at 50 rpm slow). Sim 2026-12-13, 4 balls back to back at 3500 rpm: the last
         * ball 0.3-1.3 % slow with boost vs 1.6-2.7 % without - better than doubling the flywheel, with no extra spin-up.
         */
        public static final double BOOST_RPM = 15.0;
        /**
         * I on the rpm error: slowly takes away the steady error the feed-forward and P leave (2026-12-01: 3000 rpm at a
         * 2950 target). Only within I_RANGE_RPM, so spinning up and ball hits do not wind it up.
         */
        public static final double KI = 0.003, I_RANGE_RPM = 150.0, I_MAX_POWER = 0.30;   // 0.30 (was 0.15): room to undo a feed-forward measured on the old belt

        private final DcMotorEx motor;
        private final ElapsedTime faultTimer = new ElapsedTime();
        private final ElapsedTime loopTimer = new ElapsedTime();
        private boolean encoderFault = false;
        private double volts = NOMINAL_VOLTS;
        private double targetRpm = 0.0;
        private double rpm = 0.0;
        private double lastPower = 0.0;
        private boolean boost = false;
        private final SavedNumbers saved = new SavedNumbers("flywheel_ff.txt");
        private double ffKs, ffKv;
        private double trim = 0.0;             // power added by the I term
        private final ElapsedTime dipTimer = new ElapsedTime();
        private boolean inDip = false;
        private int ballCount = 0;
        private double dipLowest = 0.0, lastRecoveryS = Double.NaN, lastDipRpm = 0.0;
        private double openLoopPower = -1.0;   // >= 0: setup test, power fixed (12 V normalised), no controller

        public Flywheel(HardwareMap hardwareMap) {
            ffKs = saved.get("ks", DEFAULT_FF_KS);
            ffKv = saved.get("kv", DEFAULT_FF_KV);
            motor = hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAME);
            if (motor != null) {
                motor.setDirection(DIRECTION);
                motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                // our controller sets the power; the encoder still gives the speed
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                // FLOAT: the wheel coasts down instead of yanking the belt to a stop
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                motor.setPower(0);
            }
        }

        public boolean isPresent() {
            return motor != null;
        }

        public void setRpm(double newRpm) {
            newRpm = Math.max(0.0, newRpm);
            targetRpm = newRpm;
        }

        /** SETUP ONLY: run at a fixed power (as if on 12 V), no speed control. Negative = back to normal. */
        public void setOpenLoop(double power12v) {
            openLoopPower = power12v;
        }

        /** Save a measured feed-forward (power at 12 V = ks + kv * rpm). */
        public void saveFeedForward(double ks, double kv) {
            ffKs = ks;
            ffKv = kv;
            saved.put("ks", ks);
            saved.put("kv", kv);
            saved.save();
        }

        public String feedForwardText() {
            return String.format(java.util.Locale.US, "ks %.3f  kv %.6f (full power ~%.0f rpm)  %s", ffKs, ffKv,
                    (1.0 - ffKs) / ffKv, saved.has("kv") ? "MEASURED" : "(guess: run the auto-tune)");
        }

        public void stop() {
            setRpm(0);
            openLoopPower = -1.0;
            lastPower = 0.0;
            if (motor != null) {
                motor.setPower(0);
            }
        }

        /** Battery voltage, read once per loop by Robot (for the feed-forward). */
        public void setBatteryVolts(double v) {
            volts = Math.max(v, 8.0);
        }

        /** Call once per loop: reads the speed and sets the power. */
        public void update() {
            if (motor == null) {
                return;
            }
            rpm = ENCODER_SIGN * motor.getVelocity() * 60.0 / TICKS_PER_REV;
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();
            double previous = lastPower;
            if (openLoopPower >= 0.0) {
                lastPower = Math.min(openLoopPower * NOMINAL_VOLTS / volts, previous + MAX_POWER_RISE_PER_S * dt);
                lastPower = Range.clip(lastPower, 0.0, 1.0);
            } else if (targetRpm <= 0.0) {
                lastPower = 0.0;   // coast
                trim = 0.0;
                faultTimer.reset();
            } else {
                double fb = encoderFault ? 0.0 : KP * (targetRpm - rpm);   // encoder fault: feed-forward only
                boolean boosting = boost && !encoderFault && targetRpm - rpm > BOOST_RPM && rpm > RISE_LIMIT_BELOW * targetRpm;
                if (!encoderFault && !boosting && Math.abs(targetRpm - rpm) < I_RANGE_RPM) {
                    trim = Range.clip(trim + KI * (targetRpm - rpm) * dt, -I_MAX_POWER, I_MAX_POWER);
                }
                double feedForward = trim + (ffKs + ffKv * targetRpm) * NOMINAL_VOLTS / volts;
                // never drive the wheel backwards to slow it: just let it coast down. The rise limit only protects the
                // drive while spinning up from slow; a ball hit at speed gets full power straight away.
                lastPower = boosting ? 1.0 : Range.clip(feedForward + fb, 0.0, 1.0);
                if (rpm < RISE_LIMIT_BELOW * targetRpm) {
                    lastPower = Math.min(lastPower, previous + MAX_POWER_RISE_PER_S * dt);
                }
                // recovery timer: how long the wheel takes to get back to speed after a ball
                double drop = targetRpm - rpm;
                if (!inDip && drop > DIP_RPM && rpm > RISE_LIMIT_BELOW * targetRpm) {
                    inDip = true;
                    ballCount++;
                    dipTimer.reset();
                    dipLowest = rpm;
                } else if (inDip) {
                    dipLowest = Math.min(dipLowest, rpm);
                    if (Math.abs(drop) <= AT_SPEED_RPM) {
                        inDip = false;
                        lastRecoveryS = dipTimer.seconds();
                        lastDipRpm = targetRpm - dipLowest;
                        RobotLog.ii("Flywheel", "ball: dropped %.0f rpm, back to speed in %.0f ms", lastDipRpm, lastRecoveryS * 1000.0);
                    }
                }
                if (lastPower > FAULT_POWER && rpm < FAULT_RPM) {   // also catches a backwards encoder (negative rpm)
                    if (faultTimer.seconds() > FAULT_TIME) {
                        encoderFault = true;   // stays until restart: check the encoder cable / direction
                    }
                } else {
                    faultTimer.reset();
                }
            }
            motor.setPower(lastPower);
        }

        public double getTargetRpm() {
            return targetRpm;
        }

        /** Goes up by one every time a ball takes speed off the wheel (a dip of more than DIP_RPM). */
        public int getBallCount() {
            return ballCount;
        }

        public double getRpm() {
            return rpm;
        }

        /** Full power whenever more than BOOST_RPM slow (the shooter turns this on while feeding). */
        public void setBoost(boolean on) {
            boost = on;
        }

        /** True from a ball's dip until the wheel is back within AT_SPEED_RPM (a ball fed now would not be counted). */
        public boolean isInDip() {
            return inDip;
        }

        /** True when the wheel is on and close enough to its target speed to shoot. */
        /** On and within this many rpm of the target (atSpeed() uses AT_SPEED_RPM). */
        public boolean within(double rpmWindow) {
            return motor != null && !encoderFault && targetRpm > 0.0 && Math.abs(rpm - targetRpm) <= rpmWindow;
        }

        public boolean atSpeed() {
            return motor != null && !encoderFault && targetRpm > 0.0 && Math.abs(rpm - targetRpm) <= AT_SPEED_RPM;
        }

        public boolean hasEncoderFault() {
            return encoderFault;
        }

        public void addTelemetry(Telemetry telemetry) {
            if (motor == null) {
                telemetry.addData("flywheel", "not in the configuration (name it \"%s\")", MOTOR_NAME);
                return;
            }
            if (encoderFault) {
                telemetry.addLine("FLYWHEEL ENCODER FAULT: speed not read. Check the encoder cable. Running feed-forward only.");
            }
            telemetry.addData("flywheel", "%s  target %.0f  actual %.0f rpm  power %.2f  trim %+.2f",
                    targetRpm <= 0 ? "off" : atSpeed() ? "READY" : "spinning up", targetRpm, rpm, lastPower, trim);
            telemetry.addData("last ball", Double.isNaN(lastRecoveryS) ? "-"
                    : String.format(java.util.Locale.US, "dropped %.0f rpm, back to speed in %.0f ms", lastDipRpm, lastRecoveryS * 1000.0));
        }
    }

    // ====================================================================================================

    /**
     * REV Color Sensor V3 behind the riser's back wall at ball 1's height (where it was in the CAD before), looking
     * through a window in the wall. Configuration name "riser_sensor" (add it as "REV Color Sensor V3" on an I2C port).
     *
     * It only uses the distance reading:
     *   under BALL1_MM ........ ball 1 is in its spot (queued under the paddle)
     *   up to STUCK_MM ........ a ball is in the riser but HIGHER than ball 1: the stalled-at-the-top case
     *   further / nothing ..... the riser is empty
     * The numbers are first guesses from the CAD (ball 1 about 4 mm from the sensor face, a ball stuck at the top of R2's
     * grip about 25 mm): check them on the telemetry line "riser" and change them here.
     *
     * Optional: if "riser_sensor" is not in the configuration, isPresent() is false and the shooter goes by the
     * flywheel's rpm dips only. It is read only while a shot is going (each I2C read costs a few ms of loop time).
     */
    public static class RiserSensor {

        public static final String SENSOR_NAME = "riser_sensor";
        public static final double BALL1_MM = 14.0, STUCK_MM = 45.0;

        private final DistanceSensor sensor;
        private double mm = Double.NaN;

        public RiserSensor(HardwareMap hardwareMap) {
            sensor = hardwareMap.tryGet(DistanceSensor.class, SENSOR_NAME);
        }

        public boolean isPresent() {
            return sensor != null;
        }

        /** Read the sensor (call once per loop while it is needed). */
        public void read() {
            if (sensor != null) {
                mm = sensor.getDistance(DistanceUnit.MM);
            }
        }

        /** Any ball in the top of the riser (ball 1's spot or stuck above it), from the last read(). */
        public boolean ballInRiser() {
            return sensor != null && !Double.isNaN(mm) && mm < STUCK_MM;
        }

        /** A ball in the riser that is NOT sitting in ball 1's spot: higher up, stuck at the top of R2's grip. */
        public boolean ballAboveBall1() {
            return ballInRiser() && mm >= BALL1_MM;
        }

        public double getMm() {
            return mm;
        }

        public void addTelemetry(Telemetry telemetry) {
            if (sensor == null) {
                telemetry.addData("riser", "no sensor (name it \"%s\")", SENSOR_NAME);
                return;
            }
            telemetry.addData("riser", "%.0f mm  %s", mm, !ballInRiser() ? "empty" : ballAboveBall1() ? "ball HIGH (stuck?)" : "ball 1 in place");
        }
    }

    // ====================================================================================================

    /**
     * The whole shot, in one place, so the TeleOp, Shot Test and (later) autonomous all shoot the same way.
     * It drives the intake, transfer, indexer, flywheel and hood together.
     *
     * Between shots the indexer stays CLOSED: the intake and transfer run together and the balls queue up
     * against the paddle (the Geckos just slip on them). shoot() then runs:
     *
     *   SPIN_UP .... flywheel to the shot's rpm, wait until it is there (or SPIN_UP_TIMEOUT)
     *   PUSH_DOWN .. transfer backwards for a moment, so the balls stop pressing on the paddle
     *   OPEN ....... indexer opens (paddle swings ~43 deg out of the riser), transfer stopped
     *   FEED ....... transfer up: the balls go up the riser into the flywheel, one after another
     *   CLEAR ...... transfer backwards for a moment so no ball is in the paddle's way, THEN the indexer closes
     *
     * The shot's rpm and hood angle are locked when shoot() is pressed, so changing the shot mid-burst does nothing
     * until the next one. The flywheel keeps spinning afterwards for the next shot.
     *
     * Speed sag: every ball takes speed off the wheel, so the next one leaves slower and would land short.
     * During FEED, a PID on the DROP from the speed the wheel had when feeding began moves the hood a little
     * FLATTER, which carries a slower ball further on these steep lobs (the shot presets sit a few degrees steep
     * of the minimum-speed angle, so flattening really does add range).
     * (2026-12-13: the robot now has the UNDERHAND shooter, "Uhand", which has NO hood. The hood code does nothing useful.)
     *
     * ================================================================================================================
     * NOTES FOR THE NEXT CLAUDE SESSION / TEST PLAN (2026-12-13). Read this before changing the shooter.
     * ================================================================================================================
     * Robot test on 2026-12-13, with the old code (one-ball bursts, 100 % feed, intake only on while RT was held):
     *   ball 1 went long, balls 2 and 3 went in, ball 4 spun forever at the top of R2.
     *
     * What CAD and the sims found (scripts in that session's scratchpad: lone/lone.py, lone/wrap.py, lone/volley.py,
     * big/wraptab.py, big/big.py, big/big2.py):
     *   - The ball path is clear. Riser, turret bore and chute: only the R2 Gecko and the Rhino touch the ball.
     *   - Ball 4 stalled because it started from REST at the top of R2. A ball that is still moving when it reaches
     *     R2 should clear it. (The sim also said 60 % feed is enough: the robot proved that WRONG on 2026-12-15, see
     *     VOLLEY_POWER.) A ball that starts still there can spin forever, so the feed now backs off and pushes again.
     *   - Ball 1 is long because every ball takes 40-60 rpm off the wheel (~1-2 %), and back-to-back balls come
     *     ~25-40 ms apart, quicker than the motor can win the speed back. 1 % less wheel speed = ~1 % slower ball
     *     = ~2 % shorter.
     *   - The CELL only accepts about +-3 % exit speed at 1.2 m, +-2 % at 2 m and +-1.4 % at 3 m (78 deg launch).
     *     So all 4 balls in = the 4 exit speeds within that window.
     *   - Monte Carlo levers, biggest first: squeeze 5 mm > 4 > 3 (more grip = less dependence on ball friction);
     *     slower feed (but 60 % strands a lone ball on the robot, see VOLLEY_POWER); more rotor inertia or gearing the wheel up (both small).
     *     The controller type (P / higher P / BOOST) barely matters. BOOST is kept: it is harmless and helps a little.
     *     The team keeps the 4 mm liner for now; 5 mm is a test to do later.
     *   - Known numbers: POLLEN = Gopher ResisDent polyethylene, 7.1 cm, 0.055 lb = 24.9 g (retailer listings; the
     *     manual gives no weight). Rotor from goBILDA's listings: 4 x steel 60 mm flywheel (115 g, 551 g cm2 each)
     *     + 3614 Rhino (85 g, plastic hub, 30A rubber tread) + hubs = ~3.0 kg cm2 (the CAD had everything as
     *     steel, 7.1). At 3500 rpm one 25 g ball should cost ~85-90 rpm. Spin-up 0 -> 3500 rpm ~1.4 s.
     *   - Still guessed: the ball stiffness (3-10 N/mm) and how much the soft 30A Rhino tread gives (the sims treat
     *     the wheel as rigid). The team decided NOT to measure these on a scale; the robot logs are used instead.
     *   - Sim with the real rotor (25 g, 4 mm, BOOST, % of volleys with all 4 in), 1.2 / 1.6 / 2.0 m:
     *       4 flywheels:  60 % feed 100 / 63 / 28   70 % 100 / 56 / 11   100 % 97 / 21 / 2
     *       6 flywheels:  60 % feed 100 / 68 / 45   (spin-up ~1.9 s)
     *       8 flywheels:  60 % feed 100 / 71 / 53   (spin-up ~2.4 s)
     *
     * !! REAL DATA 2026-12-15 (hub log, BIOBUZZ TeleOp BLUE, target 3000 rpm, volley + BOOST): the sims above are WRONG
     *   about sag. The wheel dropped 300-343 rpm (3 dips) and 557-600 rpm (2 dips, maybe several balls together), not
     *   85-90 per ball, and took 147-200 ms (300s) / 333-518 ms (big ones) to recover. That is ~10 % per dip, while the
     *   CELL window is ~+-3 % at 1.2 m, so back-to-back balls probably can NOT all go in. Do not trust the percentages
     *   or the 1.45 m "green zone" until the sim is fitted to this. Paced (one ball, wait for the wheel) may well win.
     *   Also: the first "ball: dropped ~514-557" at every spin-up is NOT a ball (the wheel passing 80 % of target).
     *
     * TESTS, in this order, and WHY:
     *   1. "Shooter Setup", Y = feed-forward auto-tune, NO balls. Everything (P, I, BOOST) sits on top of the
     *      feed-forward. Then hold RB at 3500 and 4500 rpm: actual within ~50 of the target, no hunting.
     *      Also time the spin-up from 0 to READY at 3500 with a stopwatch: sim ~1.4 s with the 3.0 kg cm2 rotor.
     *      Much longer = more friction / a weaker motor than the sim has.
     *   2. "Shot Test", ONE ball loaded, MID distance. Why: this is the lone-ball / from-rest case. It must leave
     *      the robot and must NOT sit spinning at the top of R2 with the paddle open. Then read the "volley" log
     *      line (below): the start-to-lowest drop is ONE ball's rpm cost (sim: ~85-90 rpm at 3500 rpm). Much less = the soft
     *      Rhino tread / ball is slipping (less grip than the sim): then the 5 mm liner is worth testing.
     *   3. "Shot Test", 4 balls, CLOSE / MID / FAR, 3 volleys each. Why: the "volley" log gives the real per-ball
     *      sag and how fast BOOST wins it back; landing spots: ball 1 vs ball 4. Tune the rpm so the MIDDLE balls
     *      land centred (tune with volleys, never with single balls).
     *   4. Same as 3 in PACED mode (Back + X in Shot Test), and volley at 80 % feed (Back + Y steps it; it starts at 100 %).
     *      Why: this decides volley or paced from real shots.
     *   5. Later: the 5 mm liner, same tests 2 and 3, compared with 4 mm.
     * Send the hub's robot log lines "Shooter volley" and "Flywheel ball" to Claude with the scale numbers; the
     * sims get re-run with the measured values.
     * ================================================================================================================
     */
    public static class Shooter {

        // ---- shot timing, seconds ----
        /** Transfer runs backwards this long to take the balls' push off the paddle so it swings freely. */
        public static final double PUSH_DOWN_TIME = 0.15;
        public static final double PUSH_DOWN_POWER = 0.4;
        /** Paddle swing time (43 deg on the 300 deg torque servo) before the transfer feeds. */
        public static final double OPEN_TIME = 0.20;
        /** Transfer feeds this long with the indexer open: long enough for all 4 balls. */
        public static final double FEED_TIME = 1.50;   // volley: 0.7 push + 0.2 back + 0.6 push
        /** Transfer speed while feeding a shot, picked with cycleFeedPower() (slower = the balls are spaced further apart). */
        public static final double FEED_STEP = 0.05, FEED_MIN = 0.20;   // Y: 5% slower per press, 20% wraps back to 100%
        /**
         * Feed only at speed: while feeding, the transfer pauses whenever the flywheel is more than FEED_PAUSE_RPM below its
         * target (a ball just took speed off it) and goes again once it is back within FEED_RESUME_RPM. So the balls are
         * spaced as far apart as the wheel needs, and no further, even at 100% transfer power.
         */
        public static final double FEED_PAUSE_RPM = 75.0, FEED_RESUME_RPM = 40.0;
        /**
         * Small bursts: while feeding, the transfer pushes for PULSE_ON_S, rests for PULSE_OFF_S, and so on; and after each
         * ball (seen as a flywheel dip) it waits at least BALL_GAP_S. So two balls cannot go in back to back.
         */
        /**
         * Bursts: while shooting, the transfer runs for the burst time (B + Y changes it), then rests for the gap time
         * (Y changes it), and so on; both saved on the hub. Set the burst time so each burst sends exactly one ball. The next burst also waits for
         * the flywheel to be back within FEED_PAUSE_RPM (a burst is never cut short). The indexer stays open throughout.
         */
        // tested on the robot: 0.05 s on = 1 ball, 0.12 s gap (2026-12-05)
        public static final double BURST_MIN_S = 0.02, BURST_MAX_S = 0.20, BURST_STEP_S = 0.01, BURST_DEFAULT_S = 0.05;
        public static final double GAP_MIN_S = 0.05, GAP_MAX_S = 0.30, GAP_STEP_S = 0.005, GAP_DEFAULT_S = 0.12;
        /** A shot from RB in BIOBUZZ TeleOp (not the on / off kind) is this many BALLS (counted by the flywheel's rpm dips), then the indexer closes. */
        public static final int BURSTS_PER_SHOT = 4;
        /**
         * Stuck-ball rescue (2026-12-07: the last ball sat at the top of R2's grip and bobbed). A 0.05 s burst can only
         * throw a ball that starts at least ~10 mm below the top of R2's grip window (it needs ~0.87 m/s to coast 38 mm to
         * the flywheel); the last ball has nothing behind it and stops near the top. So: if no ball reaches the flywheel
         * within BALL_WAIT_S after a burst, the transfer backs off RESCUE_BACK_S (the ball drops to the bottom of the grip,
         * a run-up) and then pushes RESCUE_PUSH_S at full power (~1.6 m/s at release). After MAX_EMPTY_TRIES tries in a
         * row with no ball the lane is taken as empty (with the riser sensor: only if it also sees no ball).
         */
        public static final double BALL_WAIT_S = 0.25, RESCUE_BACK_S = 0.08, RESCUE_BACK_POWER = 0.6, RESCUE_PUSH_S = 0.15;
        public static final int MAX_EMPTY_TRIES = 2;
        /**
         * Volley (2026-12-13, Uhand): all 4 balls in one go. The transfer runs at the feed power (Back + Y in Shot Test steps it; starts at
         * VOLLEY_POWER) for FEED_TIME with the intake on - ball 4 waits under the intake roller and needs it - and the
         * flywheel boosts. false = the old one-ball bursts.
         * ROBOT, 2026-12-15 (driver): at 60 % a LONE ball only hops and then spins forever at the top of R2. It shot when
         * the intake was pressed, most likely just after the feed had ended: the transfer had backed off (CLEAR, 0.2 s)
         * and then ran at 100 %. So the R2 sim's "60 % is enough" was WRONG. Now: 100 %, and after VOLLEY_PUSH_S the same
         * back-off (VOLLEY_BACK_S at PUSH_DOWN_POWER) gives a stalled ball a run-up, then full push again; this repeats
         * for as long as the feed lasts.
         */
        public static final boolean VOLLEY = true;
        public static final double VOLLEY_POWER = 1.00, VOLLEY_MIN_POWER = 0.60;   // MIN: lowest step for tests
        public static final double VOLLEY_PUSH_S = 0.70, VOLLEY_BACK_S = 0.20;
        /** Auto shoot: not ready for this long (tags gone) before the indexer closes; shorter gaps only pause the transfer. */
        public static final double AUTO_CLOSE_S = 2.0;
        /** After feeding (or a cancel), the transfer backs off this long before the paddle closes. */
        public static final double CLEAR_TIME = 0.20;
        /** Give up waiting for the flywheel after this long and shoot anyway (weak battery). */
        public static final double SPIN_UP_TIMEOUT = 2.5;
        /** Auto-aim: a shot waits this long for the aim and the flywheel to be ready, then gives up WITHOUT shooting. */
        public static final double AIM_TIMEOUT = 4.0;
        /** Auto-aim: if the aim is lost for this long with the indexer open, stop feeding and close it. */
        public static final double AIM_LOST_TIME = 0.15;
        /** Continuous auto-shoot: keep feeding through a not-ready blip shorter than this. */
        public static final double CONTINUOUS_LOST_TIME = 0.30;
        /** Auto-fire: the aim must stay ready this long first. */
        public static final double AUTO_FIRE_STEADY = 0.15;
        /** Auto-fire: no ball sensor, so "loaded" means the intake has run this long since the last burst. */
        public static final double LOADED_INTAKE_TIME = 0.30;
        /** Continuous auto-shoot opens once the flywheel is this close to its target. */
        public static final double OPEN_WITHIN_RPM = 100.0;

        // ---- hood sag compensation: rpm drop -> hood degrees flatter ----
        /** 0.03 = 3 deg flatter when the wheel has dropped 100 rpm since feeding began. */
        public static final double COMP_KP = 0.03, COMP_KI = 0.0, COMP_KD = 0.0005;
        public static final double COMP_MAX_DEG = 4.0;

        /** Battery saver: the flywheel switches itself off after this long with no shot. */
        public static final double IDLE_SPIN_OFF = 20.0;

        public enum State { IDLE, SPIN_UP, PUSH_DOWN, OPEN, FEED, CLEAR }

        private final Intake intake;
        private final Transfer transfer;
        private final Indexer indexer;
        private final Flywheel flywheel;
        private final Hood hood;

        private final PIDController comp = new PIDController(COMP_KP, COMP_KI, COMP_KD);
        private final ElapsedTime timer = new ElapsedTime();
        private final ElapsedTime idleTimer = new ElapsedTime();
        private State state = State.IDLE;
        private State loggedState = State.IDLE;
        private boolean flywheelOn = false;
        private boolean shootRequested = false;
        private boolean offAfterShot = false;
        private double shotRpm = 0.0, shotHood = 0.0;   // locked at the start of a shot
        private double feedStartRpm = 0.0;
        /** Volley trace for the tests above: rpm every loop during FEED, logged as one line when the feed ends. */
        private final StringBuilder volleyTrace = new StringBuilder();
        private double volleyLowRpm = 0.0, volleyLowS = 0.0;
        private String lastVolley = "";
        private double compDeg = 0.0;
        private final ElapsedTime lostTimer = new ElapsedTime();
        private final ElapsedTime steadyTimer = new ElapsedTime();
        private final ElapsedTime loopTimer = new ElapsedTime();
        private boolean gated = false, aimReady = false, autoSpin = false, autoFire = false;
        private boolean loaded = true;          // starts true: the pre-loaded balls
        private boolean continuous = false;
        private boolean volley = VOLLEY;       // Shot Test switches it (Back + X); every other OpMode uses VOLLEY
        private boolean holdOpen = false;      // manual: keep feeding until shooting is switched off
        private double intakeTime = 0.0;
        private int shotsFired = 0;
        private final SavedNumbers savedFeed = new SavedNumbers("feed_speed.txt");
        // 2026-12-04: back to 100% by default (new setting name, so the old 30% is not picked up): feed-at-speed spaces the shots now
        private double feedPower = Range.clip(savedFeed.get("power_v5", VOLLEY_POWER), VOLLEY ? VOLLEY_MIN_POWER : 0.2, 1.0);
        // new setting names, so older saved values are not picked up
        private double burstTime = Range.clip(savedFeed.get("burst_v3", BURST_DEFAULT_S), BURST_MIN_S, BURST_MAX_S);
        private double gapTime = Range.clip(savedFeed.get("gap_v2", GAP_DEFAULT_S), GAP_MIN_S, GAP_MAX_S);
        private final ElapsedTime burstClock = new ElapsedTime();
        private boolean burstOn = false, firstBurst = true;
        private int burstsDone = 0;
        /** Feed steps: WAIT (for the gap / wheel / aim), BURST, WATCH (for the ball's rpm dip), BACK + PUSH (rescue). */
        private enum Feed { WAIT, BURST, WATCH, BACK, PUSH }
        private Feed feed = Feed.WAIT;
        private int feedBallStart = 0, dipsAtBurst = 0, emptyTries = 0, rescues = 0;
        private final RiserSensor riser;
        private String feedWait = "";
        private String note = "";

        public Shooter(Intake intake, Transfer transfer, Indexer indexer, Flywheel flywheel, Hood hood, RiserSensor riser) {
            this.riser = riser;
            this.intake = intake;
            this.transfer = transfer;
            this.indexer = indexer;
            this.flywheel = flywheel;
            this.hood = hood;
        }

        /** Call at START: closes the indexer so the balls queue up. */
        public void start() {
            indexer.close();
        }

        /** Start a shot on the next update() (ignored if one is already going). Spins the flywheel up if it is off. */
        public void shoot() {
            if (state == State.IDLE) {
                shootRequested = true;
            }
        }

        /** Stop a shot. If the paddle is open, the transfer backs off first and then it closes. */
        /** Manual: first press starts shooting and it keeps feeding; next press stops (transfer backs off, indexer closes). */
        public void toggleShooting() {
            if (state == State.IDLE && !shootRequested) {
                shootRequested = true;
                holdOpen = true;
            } else {
                cancel();
            }
        }

        /** True while manual shooting is switched on. */
        public boolean isShootingOn() {
            return holdOpen && isShooting();
        }

        public void cancel() {   // (RB off in the TeleOp ends up here too)
            shootRequested = false;
            holdOpen = false;
            if (state == State.OPEN || state == State.FEED) {
                if (state == State.FEED) {
                    logFeed("cancelled");
                }
                state = State.CLEAR;
                timer.reset();
                note = "shot cancelled";
            } else if (state == State.SPIN_UP || state == State.PUSH_DOWN) {
                state = State.IDLE;
                note = "shot cancelled";
            }
        }

        /**
         * Auto-aim hook, every loop before update().
         *
         * @param gated    auto-aim is on: the indexer only opens while aimReady, and rpm / hood follow the target the
         *                 whole time instead of being locked when the shot starts
         * @param aimReady the Limelight, odometry and turret agree the shot would go in
         * @param autoSpin keep the flywheel running (one of our tags is in view)
         * @param autoFire shoot without RB when ready and loaded
         */
        public void setAim(boolean gated, boolean aimReady, boolean autoSpin, boolean autoFire) {
            this.gated = gated;
            this.aimReady = aimReady;
            this.autoSpin = autoSpin;
            this.autoFire = autoFire;
        }

        /**
         * Continuous auto-shoot ("Auto Shoot" OpMode): with auto-aim on, the indexer opens and the transfer feeds for as
         * long as the aim is ready, and closes as soon as it is not; then again next time. No buttons, no bursts.
         */
        public void setContinuous(boolean on) {
            continuous = on;
        }

        private boolean transferOut = false;

        /** Hold: TRANSFER backwards only (balls back down toward the intake), the intake does NOT spit; stops a shot. */
        public void setTransferOut(boolean on) {
            transferOut = on;
        }

        /** Volley (all 4 in one go) <-> paced (one ball, wait for the wheel, next ball). Until the OpMode ends. */
        public void toggleVolley() {
            if (state == State.IDLE) {
                volley = !volley;
            }
        }

        public String feedModeText() {
            return volley ? String.format(java.util.Locale.US, "VOLLEY at %.0f%%", feedPower * 100.0) : "PACED (one ball at a time)";
        }

        /** One log line per feed: rpm at the start, lowest, end, and the rpm every loop (ms:rpm). */
        private void logFeed(String how) {
            lastVolley = String.format(java.util.Locale.US, "%s  target %.0f  start %.0f  lowest %.0f (-%.0f) at %.0f ms  end %.0f rpm  balls %d",
                    feedModeText(), flywheel.getTargetRpm(), feedStartRpm, volleyLowRpm, feedStartRpm - volleyLowRpm,
                    volleyLowS * 1000.0, flywheel.getRpm(), ballsThisShot());
            RobotLog.ii("Shooter volley", "%s  %s  trace ms:rpm%s", how, lastVolley, volleyTrace);
        }

        /** Feed speed 5% slower: 100 -> 95 -> ... -> 20, then back to 100 %. Saved on the hub. */
        public void cycleFeedPower() {
            double next = Math.round((feedPower - FEED_STEP) * 20.0) / 20.0;
            feedPower = next < (VOLLEY ? VOLLEY_MIN_POWER : FEED_MIN) - 1e-9 ? 1.0 : next;
            savedFeed.put("power_v5", feedPower);
            savedFeed.save();
        }

        /** Burst time 0.01 s longer: 0.02 .. 0.20 s, then back to 0.02. Saved on the hub. */
        public void cycleBurstTime() {
            double next = Math.round((burstTime + BURST_STEP_S) * 100.0) / 100.0;
            burstTime = next > BURST_MAX_S + 1e-9 ? BURST_MIN_S : next;
            savedFeed.put("burst_v3", burstTime);
            savedFeed.save();
        }

        public double getBurstTime() {
            return burstTime;
        }

        /** Back to the standard feed (0.05 s burst, 0.12 s gap): every TeleOp and auto starts with this. */
        public void useStandardFeed() {
            burstTime = BURST_DEFAULT_S;
            gapTime = GAP_DEFAULT_S;
            savedFeed.put("burst_v3", burstTime);
            savedFeed.put("gap_v2", gapTime);
            savedFeed.save();
        }

        /** Gap between bursts 0.005 s longer: 0.05 .. 0.30 s, then back to 0.05. Saved on the hub. */
        public void cycleGapTime() {
            double next = Math.round((gapTime + GAP_STEP_S) * 1000.0) / 1000.0;
            gapTime = next > GAP_MAX_S + 1e-9 ? GAP_MIN_S : next;
            savedFeed.put("gap_v2", gapTime);
            savedFeed.save();
        }

        public double getGapTime() {
            return gapTime;
        }

        public double getFeedPower() {
            return feedPower;
        }

        public boolean isLoaded() {
            return loaded;
        }

        public boolean isShooting() {
            return state != State.IDLE || shootRequested;
        }

        public State getState() {
            return state;
        }

        public int getShotsFired() {
            return shotsFired;
        }

        /** Balls that reached the flywheel since this shot's feed began (its rpm dips). */
        public int ballsThisShot() {
            return flywheel.getBallCount() - feedBallStart;
        }

        public void setFlywheelOn(boolean on) {
            if (!on && isShooting()) {
                offAfterShot = true;     // never let the wheel coast down in the middle of a burst
            } else {
                flywheelOn = on;
                offAfterShot = false;
            }
        }

        public void toggleFlywheel() {
            setFlywheelOn(!isFlywheelOn());
        }

        public boolean isFlywheelOn() {
            return flywheelOn && !offAfterShot;
        }

        /**
         * Call once per loop, BEFORE Robot.update() (which runs the flywheel and turret controllers).
         *
         * @param rpm      flywheel speed for the selected shot
         * @param hoodDeg  hood angle for the selected shot (before sag compensation)
         * @param in       intake in, 0..1 (also runs the transfer up)
         * @param out      intake out (spit), 0..1
         * @param pushDown true while the driver holds "push down": transfer backwards + intake out; cancels a shot
         */
        public void update(double rpm, double hoodDeg, double in, double out, boolean pushDown) {
            if (pushDown || transferOut) {
                cancel();
            }
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();
            if (in > 0.3 && !pushDown) {
                intakeTime += dt;
                if (intakeTime > LOADED_INTAKE_TIME) {
                    loaded = true;
                }
            }
            if (!gated || !aimReady) {
                steadyTimer.reset();
            }
            if (autoFire && gated && loaded && state == State.IDLE && !pushDown && !transferOut && steadyTimer.seconds() > AUTO_FIRE_STEADY) {
                shootRequested = true;
            }
            if (continuous && gated && state == State.IDLE && !pushDown && !transferOut && steadyTimer.seconds() > AUTO_FIRE_STEADY
                    && (flywheel.within(OPEN_WITHIN_RPM) || !flywheel.isPresent())) {
                state = State.PUSH_DOWN;     // straight in: the flywheel is already at speed
                shotRpm = rpm;
                shotHood = hoodDeg;
                timer.reset();
                note = "";
            }
            if (shootRequested && state == State.IDLE) {
                shootRequested = false;
                if (!gated || holdOpen) {
                    flywheelOn = true;       // manual (RB): the wheel stays on; auto-aim runs it by itself while a tag is in view
                }
                shotRpm = rpm;
                shotHood = hoodDeg;
                state = State.SPIN_UP;
                timer.reset();
                note = "";
            }

            if (state != State.IDLE || !flywheelOn) {
                idleTimer.reset();
            } else if (idleTimer.seconds() > IDLE_SPIN_OFF) {
                flywheelOn = false;           // battery saver
                note = "flywheel off (idle)";
            }

            boolean active = state != State.IDLE;
            if (gated) {
                shotRpm = rpm;               // auto-aim: follow the target as the robot moves
                shotHood = hoodDeg;
            }
            double useRpm = active ? shotRpm : rpm;
            double useHood = active ? shotHood : hoodDeg;
            // the target is set BEFORE checking atSpeed(), so it never compares against an old target
            flywheel.setRpm(flywheelOn || autoSpin || active ? useRpm : 0.0);
            flywheel.setBoost(state == State.FEED);

            if (!gated || aimReady) {
                lostTimer.reset();
            } else if ((state == State.OPEN || state == State.FEED) && !holdOpen
                    && lostTimer.seconds() > (continuous ? AUTO_CLOSE_S : AIM_LOST_TIME)) {   // manual RB on: the bursts just wait for the aim
                if (state == State.FEED && continuous) {
                    shotsFired++;
                }
                state = State.CLEAR;         // transfer backs off, then the indexer closes; still loaded
                timer.reset();
                note = "aim lost: stopped feeding";
            }

            if (state == State.FEED || state == State.CLEAR) {
                riser.read();                // I2C: only while shooting
            }

            // ---- sequence ----
            switch (state) {
                case SPIN_UP:
                    if (gated) {
                        if (aimReady && (flywheel.atSpeed() || (continuous && flywheel.within(OPEN_WITHIN_RPM)) || !flywheel.isPresent())) {
                            state = State.PUSH_DOWN;
                            timer.reset();
                        } else if (timer.seconds() > AIM_TIMEOUT && !holdOpen) {   // manual RB on: keeps waiting until ready or RB again
                            state = State.IDLE;
                            note = aimReady ? "NOT SHOT: flywheel not at speed" : "NOT SHOT: aim not ready";
                        }
                    } else if (flywheel.atSpeed() || !flywheel.isPresent() || timer.seconds() > SPIN_UP_TIMEOUT) {
                        if (flywheel.isPresent() && !flywheel.atSpeed()) {
                            note = flywheel.hasEncoderFault() ? "shot with flywheel encoder fault" : "shot before full speed";
                        }
                        state = State.PUSH_DOWN;
                        timer.reset();
                    }
                    break;
                case PUSH_DOWN:
                    if (gated && !aimReady) {
                        state = State.SPIN_UP;        // lost it: wait again, the indexer is still closed
                        timer.reset();
                    } else if (timer.seconds() > PUSH_DOWN_TIME) {
                        indexer.open();
                        state = State.OPEN;
                        timer.reset();
                    }
                    break;
                case OPEN:
                    if (timer.seconds() > OPEN_TIME) {
                        state = State.FEED;
                        timer.reset();
                        burstClock.reset();
                        burstOn = false;
                        firstBurst = true;
                        burstsDone = 0;
                        feed = Feed.WAIT;
                        feedBallStart = flywheel.getBallCount();
                        dipsAtBurst = feedBallStart;
                        emptyTries = 0;
                        feedStartRpm = flywheel.getRpm();
                        volleyTrace.setLength(0);
                        volleyLowRpm = feedStartRpm;
                        volleyLowS = 0.0;
                        comp.reset();
                    }
                    break;
                case FEED:
                    // done: 4 balls seen at the flywheel, or the lane is empty (MAX_EMPTY_TRIES pushes with no ball, and the
                    // riser sensor - if there is one - sees nothing either). Never while the transfer is pushing.
                    boolean pushing = feed == Feed.BURST || feed == Feed.BACK || feed == Feed.PUSH;
                    boolean flywheelCounts = flywheel.isPresent() && !flywheel.hasEncoderFault();
                    boolean allShot = flywheelCounts ? ballsThisShot() >= BURSTS_PER_SHOT : burstsDone >= BURSTS_PER_SHOT;
                    boolean empty = emptyTries >= MAX_EMPTY_TRIES && !riser.ballInRiser();
                    boolean volleyDone = volley && timer.seconds() > FEED_TIME;   // back-to-back dips are too small to count
                    if (flywheel.isPresent() && volleyTrace.length() < 4000) {
                        double r = flywheel.getRpm();
                        volleyTrace.append(String.format(java.util.Locale.US, " %d:%.0f", Math.round(timer.seconds() * 1000.0), r));
                        if (r < volleyLowRpm) {
                            volleyLowRpm = r;
                            volleyLowS = timer.seconds();
                        }
                    }
                    if (!(continuous && gated) && !holdOpen && !pushing && (volleyDone || (!volley && (allShot || empty)) || timer.seconds() > 8.0)) {   // on / off and auto: until switched off / aim lost
                        logFeed("done");
                        state = State.CLEAR;
                        timer.reset();
                        shotsFired++;
                        loaded = false;
                        intakeTime = 0.0;
                    }
                    break;
                case CLEAR:
                    if (timer.seconds() > CLEAR_TIME) {
                        state = State.IDLE;
                        holdOpen = false;
                        if (offAfterShot) {
                            flywheelOn = false;
                            offAfterShot = false;
                        }
                    }
                    break;
                default:
                    break;
            }
            if (state != loggedState) {
                RobotLog.ii("Shooter", "%s -> %s  aimReady=%b  flywheel %.0f/%.0f rpm  %s", loggedState, state, aimReady,
                        flywheel.getRpm(), flywheel.getTargetRpm(), note);
                loggedState = state;
            }
            if (state == State.IDLE || state == State.SPIN_UP) {
                indexer.close();
            }

            // ---- hood (+ sag compensation while feeding) ----
            if (state == State.FEED && flywheel.isPresent() && !flywheel.hasEncoderFault()) {
                // positive when the wheel has slowed down since the feed began
                compDeg = Range.clip(comp.calculate(feedStartRpm, flywheel.getRpm()), 0.0, COMP_MAX_DEG);
            } else if (state != State.CLEAR) {
                compDeg = 0.0;
            }
            hood.setAngle(useHood + compDeg);

            // ---- intake + transfer ----
            double manual = Range.clip(in, 0, 1) - Range.clip(out, 0, 1);
            if (state == State.PUSH_DOWN || state == State.CLEAR) {
                transfer.setPower(-PUSH_DOWN_POWER);
                intake.setPower(pushDown ? -1.0 : Math.min(manual, 0.0));
            } else if (pushDown) {
                transfer.reverse();
                intake.setPower(-1.0);
            } else if (transferOut) {
                transfer.reverse();                      // transfer only: the intake stays off
                intake.setPower(0.0);
            } else if (state == State.OPEN) {
                transfer.stop();
                intake.setPower(holdOpen && out < 0.05 ? 1.0 : manual);   // manual shooting on: intake runs by itself
            } else if (state == State.FEED) {
                // bursts: run for burstTime, then watch for the ball's rpm dip; the next burst after gapTime, only when the
                // wheel is at speed (and, in auto, the aim is ready). No dip = the ball stalled: back off, then push (rescue).
                boolean wheelOk = !flywheel.isPresent() || flywheel.hasEncoderFault() || flywheel.getTargetRpm() <= 0.0
                        || flywheel.getTargetRpm() - flywheel.getRpm() < FEED_PAUSE_RPM;
                boolean aimOk = !gated || aimReady;
                boolean dipSeen = flywheel.getBallCount() > dipsAtBurst;
                boolean canWatch = flywheel.isPresent() && !flywheel.hasEncoderFault();   // no encoder: plain timed bursts
                double power = 0.0;
                if (volley) {
                    feed = Feed.WAIT;
                    boolean backOff = timer.seconds() % (VOLLEY_PUSH_S + VOLLEY_BACK_S) >= VOLLEY_PUSH_S;   // run-up for a stalled ball
                    power = !aimOk ? 0.0 : backOff ? -PUSH_DOWN_POWER : feedPower;
                } else switch (feed) {
                    case WAIT:
                        // (not during a dip: the next ball's dip would not be counted)
                        if ((firstBurst || burstClock.seconds() >= gapTime) && wheelOk && aimOk && !(canWatch && flywheel.isInDip())) {
                            feed = Feed.BURST;
                            firstBurst = false;
                            burstClock.reset();
                            dipsAtBurst = flywheel.getBallCount();
                        }
                        break;
                    case BURST:
                        power = 1.0;                             // the 0.05 s burst was tuned at full power
                        if (burstClock.seconds() >= burstTime) {
                            burstsDone++;
                            burstClock.reset();
                            feed = canWatch ? Feed.WATCH : Feed.WAIT;
                        }
                        break;
                    case WATCH:
                        if (dipSeen) {
                            emptyTries = 0;
                            feed = Feed.WAIT;                    // burstClock keeps counting the gap from the burst's end
                        } else if (burstClock.seconds() >= BALL_WAIT_S && wheelOk && aimOk) {
                            if (riser.isPresent() && !riser.ballInRiser()) {
                                emptyTries++;                    // nothing at the top: the next ball is lower, just burst again
                                feed = Feed.WAIT;
                            } else {
                                emptyTries++;                    // stalled (or no sensor to tell): run-up rescue
                                rescues++;
                                feed = Feed.BACK;
                                burstClock.reset();
                            }
                        }
                        break;
                    case BACK:
                        power = -RESCUE_BACK_POWER;
                        if (burstClock.seconds() >= RESCUE_BACK_S) {
                            feed = Feed.PUSH;
                            burstClock.reset();
                        }
                        break;
                    case PUSH:
                        power = 1.0;
                        if (burstClock.seconds() >= RESCUE_PUSH_S) {
                            feed = Feed.WATCH;
                            burstClock.reset();
                        }
                        break;
                    default:
                        break;
                }
                burstOn = feed == Feed.BURST || feed == Feed.BACK || feed == Feed.PUSH;
                feedWait = volley ? (aimOk ? "volley" : "waiting for aim") : feed == Feed.BURST ? "burst" : feed == Feed.BACK || feed == Feed.PUSH ? "RESCUE (stuck ball)"
                        : !aimOk ? "waiting for aim" : !wheelOk ? "waiting for flywheel" : feed == Feed.WATCH ? "watching for the ball" : "gap";
                transfer.setPower(power);
                intake.setPower(aimOk || holdOpen ? 1.0 : Math.max(manual, 0.0));   // always on while feeding: ball 4 needs the intake   // manual shooting on: intake runs by itself; otherwise only with RT
            } else {
                intake.setPower(manual);
                if (in > 0.05) {
                    transfer.up();                       // intake and transfer run together
                } else {
                    transfer.stop();
                }
            }
        }

        public void stop() {
            state = State.IDLE;
            shootRequested = false;
            flywheelOn = false;
            offAfterShot = false;
            gated = aimReady = autoSpin = autoFire = false;
        }

        public void addTelemetry(Telemetry telemetry) {
            telemetry.addData("shooter", "%s%s  flywheel %s  feed %.0f%%  hood comp +%.1f deg  shots %d  %s",
                    state, state == State.FEED ? " (" + feedWait + ")" : "", isFlywheelOn() ? "ON" : autoSpin ? "AUTO" : "off",
                    feedPower * 100.0, compDeg, shotsFired, note);
            telemetry.addData("balls", "this shot %d  bursts %d  stuck-ball rescues %d (total)", ballsThisShot(), burstsDone, rescues);
            if (!lastVolley.isEmpty()) {
                telemetry.addData("last volley", lastVolley);   // write these down for the tests in the notes above Shooter
            }
            if (!indexer.isCalibrated()) {
                telemetry.addLine("INDEXER NOT CALIBRATED: it stays shut, nothing can be shot. Run Servo Calibration.");
            }
        }
    }

    // ====================================================================================================

    /**
     * Three shots to pick between until the Limelight aims for us: CLOSE, MID, FAR. Each one is a
     * flywheel speed and a hood angle, tuned with the Shot Test OpMode and kept on the Control Hub.
     *
     * Starting numbers are worked out from the field (2026-11-29, no air drag):
     *   - the upward CELL's opening centre is 1.51 m above the tiles (opening 1.359 .. 1.666 m); the opening
     *     faces outward and 30 deg up, so a ball is best coming DOWN at about 30 .. 55 deg;
     *   - the ball leaves about 0.37 m above the tiles, launch angle = 90 - hood angle;
     *   - ball speed ~ half the Rhino wheel's surface speed (72 mm wheel);
     *   - the HIVE is in the field centre and the far wall limits how far back the robot can be.
     *
     *   shot    turret -> point under the opening   hood   calc rpm   start rpm (+10% for drag / slip)
     *   CLOSE   0.60 m                              11     ~2650      2900
     *   MID     1.00 m                              17     ~2755      3050
     *   FAR     1.35 m                              21     ~2875      3150
     *
     * Each hood angle is a few degrees STEEPER than the one needing the least speed, so the sag compensation in
     * Shooter (hood flatter when the wheel is slow) really adds range. 100 rpm off moves the ball about 15 .. 20 cm
     * up or down at the opening, so tune the rpm in 25 rpm steps.
     */
    public static class ShotPresets {

        public static final String[] NAMES = {"CLOSE", "MID", "FAR"};
        /** Horizontal distance from the turret's axis to the point under the CELL opening's centre, metres. */
        public static final double[] DISTANCE_M = {0.60, 1.00, 1.35};
        private static final double[] DEFAULT_RPM = {2900.0, 3050.0, 3150.0};
        private static final double[] DEFAULT_HOOD = {11.0, 17.0, 21.0};

        public static final double MIN_RPM = 1000.0, MAX_RPM = 5500.0;

        private final SavedNumbers saved = new SavedNumbers("shot_presets.txt");
        private final double[] rpm = new double[NAMES.length];
        private final double[] hood = new double[NAMES.length];
        private int index = 1;   // start on MID

        public ShotPresets() {
            for (int i = 0; i < NAMES.length; i++) {
                rpm[i] = saved.get("rpm_" + i, DEFAULT_RPM[i]);
                hood[i] = saved.get("hood_" + i, DEFAULT_HOOD[i]);
            }
        }

        public void select(int i) {
            index = Range.clip(i, 0, NAMES.length - 1);
        }

        /** CLOSE -> MID -> FAR -> CLOSE ... */
        public void cycle() {
            index = (index + 1) % NAMES.length;
        }

        public int index() {
            return index;
        }

        public String name() {
            return NAMES[index];
        }

        public double distance() {
            return DISTANCE_M[index];
        }

        public double rpm() {
            return rpm[index];
        }

        public double hood() {
            return hood[index];
        }

        public void trimRpm(double delta) {
            rpm[index] = Range.clip(rpm[index] + delta, MIN_RPM, MAX_RPM);
        }

        public void trimHood(double delta) {
            hood[index] = Range.clip(hood[index] + delta, Hood.STEEP_DEG, Hood.FLAT_DEG);
        }

        /** Write all three shots to the hub. */
        public void save() {
            for (int i = 0; i < NAMES.length; i++) {
                saved.put("rpm_" + i, rpm[i]);
                saved.put("hood_" + i, hood[i]);
            }
            saved.save();
        }

        public void addTelemetry(Telemetry telemetry) {
            telemetry.addData("shot", "%s  %.0f rpm  hood %.1f deg  (%.2f m)  %s", name(), rpm(), hood(), distance(),
                    saved.loadedFromHub() ? "" : "(calculated, not tuned yet)");
        }
    }

    // ====================================================================================================

    /**
     * Limelight 3A, configuration name "limelight", mounted on the turret.
     *
     * PIPELINE (9, set up 2026-12-02) must be an AprilTag pipeline: family 36h11, tag size 82.55 mm, full 3D on. The camera pose and field
     * map in the Limelight's web page are NOT used: the camera's place is in HiveTracker.
     *
     * Optional: if "limelight" is not in the configuration, everything here does nothing.
     */
    public static class Vision {

        public static final String DEVICE_NAME = "limelight";
        public static final int PIPELINE = 9;
        /** Results older than this are ignored (cable out, camera restarting). */
        public static final long MAX_STALENESS_MS = 100;

        private final Limelight3A limelight;
        private double lastTimestamp = Double.NaN;
        private double frameTime = 0.0;

        public Vision(HardwareMap hardwareMap) {
            limelight = hardwareMap.tryGet(Limelight3A.class, DEVICE_NAME);
            if (limelight != null) {
                limelight.setPollRateHz(100);
                limelight.pipelineSwitch(PIPELINE);
                limelight.start();
            }
        }

        public boolean isPresent() {
            return limelight != null;
        }

        public boolean isConnected() {
            return limelight != null && limelight.isConnected();
        }

        /** The tags in a NEW camera frame, or null if there is nothing new. frameTime() then says when it was taken. */
        public List<HiveTracker.Tag> newFrame(double now) {
            if (limelight == null) {
                return null;
            }
            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS
                    || result.getTimestamp() == lastTimestamp) {
                return null;
            }
            lastTimestamp = result.getTimestamp();
            frameTime = now - (result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency()) / 1000.0;
            List<HiveTracker.Tag> tags = new ArrayList<>();
            for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
                Position p = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER);
                tags.add(new HiveTracker.Tag(f.getFiducialId(), p.x, p.y, p.z));
            }
            return tags;
        }

        public double frameTime() {
            return frameTime;
        }

        public void stop() {
            if (limelight != null) {
                limelight.stop();
            }
        }
    }

    // ====================================================================================================

    /**
     * Auto-aim: camera + odometry -> turret direction, flywheel speed and hood angle, also while driving.
     *
     *   readSensors() .. every loop, right after the odometry: feeds the HIVE tracker
     *   update() ....... every loop: works out the aim and steers the turret
     *   isReady() ...... the shot would go in now: the Shooter only opens the indexer while this is true
     */
    public static class AutoAim {

        /** The target is worked out for this far ahead, to make up for the turret's and the loop's delay. */
        public static final double LOOK_AHEAD_S = 0.05;
        /** The robot's turning is allowed for this far ahead (turret delay). */
        public static final double TURN_LOOK_AHEAD_S = 0.04;
        /**
         * How much of the robot's own driving is added to the aim (1 = all of it, 0 = none). 2026-12-04: the turret moved
         * too much while driving, so these are toned down. Raise them if shots fall behind while driving / turning.
         */
        public static final double MOVE_LEAD_SCALE = 0.2, TURN_FOLLOW_SCALE = 0.6;
        /**
         * Searching. HIVE never found: the turret sweeps its whole range at SWEEP_DEG_S. Once found, the HIVE's pivot does
         * not move, so the turret keeps aiming at it from the odometry alone when the tags drop out (what turret teams
         * do: odometry aims, the camera only corrects). Only if the camera sees NONE of our tags for SEARCH_AFTER_S while
         * they should be in view does it swing round the expected direction, WOBBLE_START_DEG growing to WOBBLE_MAX_DEG,
         * one swing every WOBBLE_PERIOD_S: slow enough (under MAX_CAMERA_TURN_DEG_S) that frames still count.
         * 2026-12-04: was 0.6 s / 10..35 deg / 1.2 s: the swing turned the camera at up to 180 deg/s, so its frames were
         * thrown away as blurred and it went on searching; and it searched when tags were seen but not used.
         */
        public static final double SWEEP_DEG_S = 60.0, SWEEP_EDGE_DEG = 10.0;
        /**
         * Tags should be in view but NONE of ours seen for this long (after searching round): the HIVE estimate is
         * thrown away and the turret sweeps for the tags again, instead of following a wrong estimate into nowhere.
         */
        public static final double FORGET_AFTER_S = 5.0;
        public static final double SEARCH_AFTER_S = 2.0, WOBBLE_START_DEG = 8.0, WOBBLE_MAX_DEG = 20.0, WOBBLE_GROW_DEG_S = 6.0, WOBBLE_PERIOD_S = 2.4;
        /** Camera frames taken while turning faster than this (robot + turret) are too blurred and late to use. */
        public static final double MAX_CAMERA_TURN_DEG_S = 90.0;
        /** The flywheel keeps running this long after our tags leave the picture. */
        public static final double SPIN_HOLD_S = 1.5;

        // ---- ready to shoot ----
        /** With no tags in view, shoot on the odometry alone for at most this long after the last tag (the turret goes on tracking after that). */
        public static final double MAX_AGE_S = 8.0;
        /** Tags that should be in view but have been missing this long: the HIVE has probably tipped, do not shoot. */
        public static final double TIP_SUSPECT_S = 0.50;
        public static final double MAX_SPEED_M_S = 1.5, MAX_TURN_DEG_S = 180.0;   // 2026-12-02: was 1.0 and 90, too strict to shoot on the move
        /** Further round to the side than this, the ball would hit the opening's side. */
        public static final double MAX_APPROACH_DEG = 55.0;   // 2026-12-02: was 40; the opening is still 11 in wide for the ball at 55
        /** Turret error allowed, as a miss at the opening. */
        public static final double MAX_MISS_M = 0.08;
        /** Once ready, it stays ready until the aim error is this many times the allowed one (no flicker on the edge). */
        public static final double KEEP_READY_FACTOR = 1.75;
        /** Robot speeds below this are taken as standing still (no aim-ahead jitter when parked). */
        public static final double STILL_M_S = 0.05;
        private static final double VELOCITY_TAU_S = 0.12;

        private final Odometry odometry;
        private final Turret turret;
        private final Vision vision;
        private final SavedNumbers savedRatios = new SavedNumbers("shot_ratio.txt");
        private final SavedNumbers savedShots = new SavedNumbers("shot_table.txt");
        private final SavedNumbers savedAlliance = new SavedNumbers("alliance.txt");

        public final HiveTracker hive = new HiveTracker();
        public final ShotModel model = new ShotModel();
        /** Driver's corrections. */
        public double trimDeg = 0.0, rpmTrim = 0.0;
        /** Not ready if no tag has been used for this long (MAX_AGE_S = shoot on odometry; Auto Shoot uses a short one). */
        public double sightTimeoutS = MAX_AGE_S;
        private final TurretSmoother smoother = new TurretSmoother();
        private double lastUpdate = 0.0;
        private boolean wasTracking = false;
        private double sweepDir = 1.0, wobbleStart = Double.NaN;
        private boolean searching = false;
        // ---- once-a-second log of what held the shot back ----
        private final java.util.LinkedHashMap<String, Double> reasonTime = new java.util.LinkedHashMap<>();
        private double logStart = 0.0, errSum = 0.0, errN = 0.0;
        private int framesIn = 0, framesTurning = 0;

        private boolean enabled = true;
        private HiveTracker.Aim aim = null;
        private double[] velocity = {0.0, 0.0, 0.0}, useVelocity = {0.0, 0.0, 0.0};
        private String notReady = "";
        private boolean ready = false;
        private boolean odometryOk = false;
        private double lastCameraDeg = Double.NaN, lastTime = 0.0, cameraTurn = 0.0;

        public AutoAim(Odometry odometry, Turret turret, Vision vision) {
            this.odometry = odometry;
            this.turret = turret;
            this.vision = vision;
            hive.setAlliance(savedAlliance.get("red", 1.0) > 0.5);
            for (String name : savedShots.names()) {
                if (name.startsWith("h_")) {
                    try {
                        String cm = name.substring(2);
                        if (savedShots.has("r_" + cm)) {
                            model.putTuned(Integer.parseInt(cm) / 100.0, savedShots.get(name, 17.0), savedShots.get("r_" + cm, 3000.0));
                        }
                    } catch (NumberFormatException e) {
                        // not one of ours: skip it
                    }
                }
            }
            for (String name : savedRatios.names()) {
                if (name.startsWith("cm_")) {
                    try {
                        model.putRatio(Integer.parseInt(name.substring(3)) / 100.0, savedRatios.get(name, 0.0));
                    } catch (NumberFormatException e) {
                        // not one of ours: skip it
                    }
                }
            }
        }

        private static double now() {
            return System.nanoTime() / 1.0e9;
        }

        /** The driver chose (X / B during INIT): replaces the auto-pick. */
        public void setAlliance(boolean red) {
            hive.pickAlliance(red);
            savedAlliance.put("red", red ? 1.0 : 0.0);
            savedAlliance.save();
        }

        public boolean isRed() {
            return hive.isRed();
        }

        public void setEnabled(boolean on) {
            enabled = on;
        }

        public boolean isEnabled() {
            return enabled;
        }

        /** Aiming right now: switched on, odometry working and the HIVE found. */
        public boolean isTracking() {
            return enabled && aim != null;
        }

        public HiveTracker.Aim getAim() {
            return aim;
        }

        /** One of our tags is in view (or was a moment ago). */
        public boolean seesTag() {
            return hive.visibleAge(now()) < SPIN_HOLD_S;
        }

        public boolean isReady() {
            return ready;
        }

        public double rpm(double fallback) {
            return isTracking() ? Range.clip(model.shotFor(aim.shotDistance)[1] + rpmTrim, ShotPresets.MIN_RPM, ShotPresets.MAX_RPM) : fallback;
        }

        public double hood(double fallback) {
            return isTracking() ? Range.clip(model.shotFor(aim.shotDistance)[0], Hood.MIN_DEG, Hood.MAX_DEG) : fallback;
        }

        /** Save a shot that works (hood + rpm) at this distance; auto uses it from now on. Nearest 5 cm, so repeating a spot replaces it. */
        public boolean saveShot(double distance, double hoodDeg, double rpm) {
            if (!ShotModel.inRange(distance)) {
                return false;
            }
            int cm = (int) (Math.round(distance * 20.0) * 5);
            model.putTuned(cm / 100.0, hoodDeg, rpm);
            savedShots.put("h_" + cm, hoodDeg);
            savedShots.put("r_" + cm, rpm);
            savedShots.save();
            return true;
        }

        /** Save an rpm that works at this distance: the model asks for exactly that there from now on. */
        public boolean saveRatio(double distance, double rpm) {
            double ratio = model.ratioFromRpm(distance, rpm);
            if (!ShotModel.inRange(distance) || ratio < ShotModel.MIN_RATIO || ratio > ShotModel.MAX_RATIO) {
                return false;
            }
            int cm = (int) (Math.round(distance * 20.0) * 5);     // nearest 5 cm, so repeating a spot replaces it
            model.putRatio(cm / 100.0, ratio);
            savedRatios.put("cm_" + cm, ratio);
            savedRatios.save();
            rpmTrim = 0.0;
            return true;
        }

        /** Right after the odometry is read. Also runs before START, so the HIVE can already be known. */
        public void readSensors() {
            double t = now();
            List<HiveTracker.Tag> tags = vision.newFrame(t);
            if (tags != null) {
                hive.noteVisible(vision.frameTime(), tags);
            }
            double x = odometry.getX(), y = odometry.getY(), h = odometry.getHeadingRadians();
            odometryOk = odometry.isReady() && !Double.isNaN(x) && !Double.isNaN(y) && !Double.isNaN(h);
            if (!odometryOk) {
                return;
            }
            double cameraDeg = Math.toDegrees(h) + turret.getAngleDeg();
            if (!Double.isNaN(lastCameraDeg) && t - lastTime > 0.002) {
                double rate = Math.toDegrees(HiveTracker.wrap(Math.toRadians(cameraDeg - lastCameraDeg))) / (t - lastTime);
                cameraTurn += 0.3 * (rate - cameraTurn);
            }
            lastCameraDeg = cameraDeg;
            lastTime = t;
            hive.addPose(t, x, y, h, turret.getAngleDeg());
            if (tags != null) framesIn++;
            if (tags != null && Math.abs(cameraTurn) < MAX_CAMERA_TURN_DEG_S) {
                hive.addFrame(vision.frameTime(), tags);
            } else if (tags != null) {
                framesTurning++;
            }
        }

        /** Work out the aim and, while tracking, steer the turret. */
        public void update() {
            double t = now(), dt = t - lastUpdate;
            lastUpdate = t;
            double[] raw = hive.velocity();
            double k = Math.min(1.0, Math.max(dt, 0.0) / VELOCITY_TAU_S);
            for (int i = 0; i < 3; i++) velocity[i] += (raw[i] - velocity[i]) * k;
            double[] steady = velocity.clone();
            if (Math.hypot(steady[0], steady[1]) < STILL_M_S) { steady[0] = 0.0; steady[1] = 0.0; }
            if (Math.abs(steady[2]) < Math.toRadians(3.0)) steady[2] = 0.0;
            useVelocity = steady;
            aim = odometryOk && enabled ? aimIn(LOOK_AHEAD_S) : null;
            if (aim == null) {
                wasTracking = false;
                turret.setTargetSpeed(0.0);
                ready = false;
                notReady = !enabled ? "auto-aim off" : !vision.isPresent() ? "no 'limelight' in the configuration"
                        : !odometryOk ? "odometry not ready" : "HIVE not seen yet: SEARCHING (sweeping the turret)";
                // never found (or lost for good): sweep the turret's whole range, starting from wherever it is
                searching = enabled && odometryOk && vision.isPresent();
                if (searching) {
                    double next = turret.getTargetDeg() + sweepDir * SWEEP_DEG_S * Math.min(Math.max(dt, 0.0), 0.1);
                    if (next > Turret.MAX_DEG - SWEEP_EDGE_DEG) { next = Turret.MAX_DEG - SWEEP_EDGE_DEG; sweepDir = -1.0; }
                    if (next < Turret.MIN_DEG + SWEEP_EDGE_DEG) { next = Turret.MIN_DEG + SWEEP_EDGE_DEG; sweepDir = 1.0; }
                    turret.setTargetDeg(next);
                }
                logReasons(dt);
                return;
            }
            // Steer in FIELD directions. The HIVE's direction on the field hardly changes when the robot turns, so it
            // is smoothed there (no jerks from camera jitter); the robot's own turning is taken off straight away,
            // using the Pinpoint's gyro, so the turret counter-turns smoothly with it instead of catching up in a jerk.
            double headingDeg = Math.toDegrees(odometry.getHeadingRadians());
            double turnDegS = Math.toDegrees(odometry.getTurnRate());
            if (Double.isNaN(turnDegS) || Math.abs(turnDegS) > 2000.0) turnDegS = Math.toDegrees(useVelocity[2]);
            turnDegS *= TURN_FOLLOW_SCALE;
            double fieldTarget = aim.fieldDeg + trimDeg;
            // tags should be in view but are not coming in: swing round the expected direction until they are found again
            boolean lost = hive.age(t) > SEARCH_AFTER_S && hive.visibleAge(t) > SEARCH_AFTER_S
                    && hive.tagsExpected(odometry.getX(), odometry.getY(), odometry.getHeadingRadians(), turret.getAngleDeg());
            if (lost) {
                if (Double.isNaN(wobbleStart)) wobbleStart = t;
                double s = t - wobbleStart;
                double amp = Math.min(WOBBLE_START_DEG + WOBBLE_GROW_DEG_S * s, WOBBLE_MAX_DEG);
                fieldTarget += amp * Math.sin(2.0 * Math.PI * s / WOBBLE_PERIOD_S);
            } else if (hive.age(t) < 0.2 || hive.visibleAge(t) < 0.2) {
                wobbleStart = Double.NaN;     // tags back: stop swinging
            }
            searching = lost;
            if (lost && hive.age(t) > FORGET_AFTER_S && hive.visibleAge(t) > FORGET_AFTER_S) {
                hive.forgetHive();             // not confirmed by the camera for too long: look for it again
                wobbleStart = Double.NaN;
                RobotLog.ii("AutoAim", "HIVE forgotten: tags should be in view but none seen for %.0f s; searching again", FORGET_AFTER_S);
            }
            if (!wasTracking || !smoother.isStarted()) {
                smoother.reset(turret.getAngleDeg() + headingDeg);
                wasTracking = true;
            }
            fieldTarget = smoother.setpoint() + Math.toDegrees(HiveTracker.wrap(Math.toRadians(fieldTarget - smoother.setpoint())));
            smoother.update(fieldTarget, dt);
            double aheadDeg = headingDeg + turnDegS * TURN_LOOK_AHEAD_S;    // where the robot will be pointing a moment from now
            turret.setTargetDirection(smoother.setpoint() - aheadDeg);
            turret.setTargetSpeed(turret.atLimit() ? 0.0 : smoother.speed() - turnDegS);
            checkReady();
            logReasons(dt);
        }

        private HiveTracker.Aim aimIn(double ahead) {
            double[] lead = {useVelocity[0] * MOVE_LEAD_SCALE, useVelocity[1] * MOVE_LEAD_SCALE, useVelocity[2]};
            return hive.aim(odometry.getX() + useVelocity[0] * ahead, odometry.getY() + useVelocity[1] * ahead,
                    odometry.getHeadingRadians() + useVelocity[2] * ahead, lead, model);
        }

        private void checkReady() {
            // where the turret should point NOW (the target above is a little ahead of it while moving)
            HiveTracker.Aim current = aimIn(0.0);
            double error = Math.abs(Math.toDegrees(HiveTracker.wrap(
                    Math.toRadians(current.turretDeg + trimDeg - turret.getAngleDeg()))));
            double allowed = Range.clip(Math.toDegrees(MAX_MISS_M / Math.max(current.shotDistance, 0.1)), 1.5, 5.0);
            if (ready) {
                allowed *= KEEP_READY_FACTOR;
            }
            if (current.approachDeg > 90.0) {
                notReady = "wrong side: the CELL that is up is on the " + hive.upCell();
            } else if (!ShotModel.inRange(current.shotDistance)) {
                notReady = current.shotDistance < ShotModel.MIN_DISTANCE_M ? "too close" : "too far";
            } else if (current.approachDeg > MAX_APPROACH_DEG) {
                notReady = "too far round to the side";
            } else if (hive.age(now()) > TIP_SUSPECT_S && hive.tagsExpected(odometry.getX(), odometry.getY(),
                    odometry.getHeadingRadians(), turret.getAngleDeg())) {
                notReady = "tags should be in view but are not: HIVE tipped or tags blocked?";
            } else if (hive.age(now()) > Math.min(MAX_AGE_S, sightTimeoutS)) {
                notReady = sightTimeoutS < MAX_AGE_S ? "tags not in view" : "tags not seen for a while";
            } else if (Math.hypot(velocity[0], velocity[1]) > MAX_SPEED_M_S) {
                notReady = "driving too fast";
            } else if (Math.abs(Math.toDegrees(velocity[2])) > MAX_TURN_DEG_S) {
                notReady = "turning too fast";
            } else if (error > allowed) {
                notReady = turret.atLimit() ? "turret at its limit: turn the robot" : "turret still moving";
            } else {
                notReady = "";
            }
            ready = notReady.isEmpty();
            errSum += error;
            errN++;
        }

        /** Every loop at the end of update(): adds up the time spent on each reason; writes one log line a second. */
        private void logReasons(double dt) {
            String key = ready ? "READY" : notReady;
            reasonTime.put(key, reasonTime.getOrDefault(key, 0.0) + Math.max(0.0, Math.min(dt, 0.2)));
            double t = now();
            if (t - logStart < 1.0) return;
            StringBuilder s = new StringBuilder();
            for (java.util.Map.Entry<String, Double> e : reasonTime.entrySet()) {
                s.append(String.format(Locale.US, "%s %.0f%%; ", e.getKey(), 100.0 * e.getValue() / (t - logStart)));
            }
            int[] st = hive.stats;
            RobotLog.ii("AutoAim", "%s| frames in %d, turning-skipped %d, ours %d, used %d, bad-height %d (last %.2f m), jumped %d, no-direction %d, old %d | " +
                    "tag age %.2f s, turret err %.1f deg, dist %s, camera turn %.0f deg/s | odom x %.2f y %.2f h %.0f, speed %.2f m/s turn %.0f deg/s, aim-ahead %s | odometry check: %s",
                    s, framesIn, framesTurning, st[0], st[1], st[2], hive.lastTagHeight(), st[3], st[4], st[5],
                    Math.min(hive.age(t), 99.0), errN > 0 ? errSum / errN : -1.0,
                    aim == null ? "-" : String.format(Locale.US, "%.2f m", aim.shotDistance), cameraTurn,
                    odometry.getX(), odometry.getY(), Math.toDegrees(odometry.getHeadingRadians()),
                    Math.hypot(useVelocity[0], useVelocity[1]), Math.toDegrees(useVelocity[2]),
                    aim == null ? "-" : String.format(Locale.US, "%.2f m", aim.lead), hive.odometryCheck());
            reasonTime.clear();
            java.util.Arrays.fill(st, 0);
            framesIn = framesTurning = 0;
            errSum = errN = 0.0;
            logStart = t;
        }

        public void addTelemetry(Telemetry telemetry) {
            telemetry.addData("alliance", "%s  (%s)  X = BLUE, B = RED to change",
                    !hive.isAllianceDecided() ? "?" : hive.isRed() ? "RED" : "BLUE", hive.allianceSource());
            telemetry.addData("AUTO-AIM", "%s  %s  %s%s", hive.isRed() ? "RED" : "BLUE", enabled ? "on" : "OFF",
                    ready ? "READY TO SHOOT" : "not ready: " + notReady, searching ? "  [SEARCHING for tags]" : "");
            if (aim != null) {
                telemetry.addData("target", "%.2f m (shoot for %.2f, lead %.2f)  %.0f deg off straight  up: %s",
                        aim.distance, aim.shotDistance, aim.lead, aim.approachDeg, hive.upCell());
                telemetry.addData("robot", "%.2f m out, %.2f m across from the HIVE pivot", aim.robotOut, aim.robotAcross);
                double[] sh = model.shotFor(aim.shotDistance);
                telemetry.addData("auto shot", "%.0f rpm  hood %.1f deg  (%d tuned shots saved)  aim trim %+.0f deg",
                        sh[1] + rpmTrim, Range.clip(sh[0], Hood.MIN_DEG, Hood.MAX_DEG), model.tunedPoints(), trimDeg);
            }
            telemetry.addData("odometry check", hive.odometryCheck());
            double age = hive.age(now());
            telemetry.addData("limelight", "%s  tags %s  height %.2f m (want %.2f up / %.2f down)  %s",
                    !vision.isPresent() ? "NOT CONFIGURED" : vision.isConnected() ? "ok" : "NOT CONNECTED",
                    hive.lastTagIds().isEmpty() ? "-" : hive.lastTagIds(), hive.lastTagHeight(),
                    HiveTracker.TAG_UP_HEIGHT_M, HiveTracker.TAG_DOWN_HEIGHT_M,
                    age > 60.0 ? "" : String.format(Locale.US, "used %.1f s ago", age));
        }
    }

    // ====================================================================================================

    /**
     * A goBILDA 300 deg torque servo with two calibrated ends (for example the hood's STEEP and FLAT stops).
     * Both ends are found ON THE ROBOT with the "Servo Calibration" OpMode and saved on the Control Hub.
     *
     * Until BOTH ends are saved, the normal methods (goTo...) do nothing, so a servo that was fitted at some
     * random spline position is never driven into a hard stop by a guess. Only calibration moves it then.
     *
     * Nothing is commanded until a method here is called, so nothing moves on INIT.
     * Optional: if the servo is not in the configuration, everything here does nothing.
     */
    public static class CalibratedServo {

        /** goBILDA torque servo: 300 degrees over 500 .. 2500 microseconds. */
        public static final double RANGE_DEG = 300.0;   // the default; the hood is a 5-turn servo (Hood.SERVO_RANGE_DEG)
        /** Calibration nudge speed at full stick, position units per second (0.10 = 30 deg/s). */
        public static final double NUDGE_RATE = 0.10;

        private final String name, endA, endB;
        private final double rangeDeg;   // servo degrees over the full 0 .. 1 position range
        private final ServoImplEx servo;
        private final SavedNumbers saved;
        private double posA, posB;
        private double target = 0.5;
        private boolean commanded = false;

        /**
         * @param travelDeg servo degrees between the two ends (from the CAD), only used for the starting guesses
         */
        public CalibratedServo(HardwareMap hardwareMap, String configName, String endA, String endB, double travelDeg) {
            this(hardwareMap, configName, endA, endB, travelDeg, RANGE_DEG);
        }

        /** @param rangeDeg servo degrees over the full position range: 300 for the torque servos, about 1800 for a 5-turn */
        public CalibratedServo(HardwareMap hardwareMap, String configName, String endA, String endB, double travelDeg, double rangeDeg) {
            this.rangeDeg = rangeDeg;
            this.name = configName;
            this.endA = endA;
            this.endB = endB;
            servo = hardwareMap.tryGet(ServoImplEx.class, configName);
            if (servo != null) {
                servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
            saved = new SavedNumbers(configName + "_ends.txt");
            double half = travelDeg / rangeDeg / 2.0;
            posA = saved.get(endA, 0.5 - half);
            posB = saved.get(endB, 0.5 + half);
        }

        public boolean isPresent() {
            return servo != null;
        }

        /** True once both ends have been saved from the robot. */
        public boolean isCalibrated() {
            return saved.has(endA) && saved.has(endB);
        }

        public void goToA() {
            goToFraction(0.0);
        }

        public void goToB() {
            goToFraction(1.0);
        }

        /** 0 = end A, 1 = end B, anything between. Does nothing until calibrated. */
        public void goToFraction(double t) {
            if (isCalibrated()) {
                send(posA + Range.clip(t, 0.0, 1.0) * (posB - posA));
            }
        }

        /** Where the servo is between the ends: 0 = A, 1 = B. */
        public double getFraction() {
            return Math.abs(posB - posA) < 1e-6 ? 0.0 : (target - posA) / (posB - posA);
        }

        public double getPosition() {
            return target;
        }

        // ---- calibration only ----

        /** Middle of the servo's 300 degrees. Use with the part OFF the servo, then fit the part at mid-travel. */
        public void centre() {
            send(0.5);
        }

        /** Move slowly, no limits. direction -1 .. +1 (stick), seconds = loop time. */
        public void nudge(double direction, double seconds) {
            if (!commanded && isCalibrated()) {
                return;   // the servo could be anywhere: send it to a saved end first, then nudge from there
            }
            send(target + Range.clip(direction, -1.0, 1.0) * NUDGE_RATE * (RANGE_DEG / rangeDeg) * seconds);
        }

        /** Small calibrated nudge (inside the saved ends) for the TeleOp's fine adjustment. */
        public void nudgeWithinEnds(double direction, double seconds) {
            if (isCalibrated()) {
                double lo = Math.min(posA, posB), hi = Math.max(posA, posB);
                send(Range.clip(target + direction * NUDGE_RATE * (RANGE_DEG / rangeDeg) * 0.3 * seconds, lo, hi));
            }
        }

        public void saveHereAsA() {
            if (commanded) {
                posA = target;
                store();
            }
        }

        public void saveHereAsB() {
            if (commanded) {
                posB = target;
                store();
            }
        }


        /** Take both ends from somewhere else (e.g. an older settings file) and save them. */
        public void importEnds(double a, double b) {
            posA = Range.clip(a, 0.0, 1.0);
            posB = Range.clip(b, 0.0, 1.0);
            store();
        }
        public boolean wasCommanded() {
            return commanded;
        }

        public void addTelemetry(Telemetry telemetry, String state) {
            if (servo == null) {
                telemetry.addData(name, "not in the configuration (name it \"%s\")", name);
                return;
            }
            if (!isCalibrated()) {
                telemetry.addData(name, "NOT CALIBRATED: run Servo Calibration (won't move until then)");
                return;
            }
            telemetry.addData(name, "%s  (servo %.3f)", commanded ? state : "not moved yet", target);
        }

        public void addCalibrationTelemetry(Telemetry telemetry) {
            telemetry.addData(name, "%s  servo %.3f (%.0f deg)  %s %.3f  %s %.3f  %s",
                    servo == null ? "NOT CONFIGURED" : commanded ? "" : "not moved yet",
                    target, target * rangeDeg, endA, posA, endB, posB,
                    isCalibrated() ? "SAVED" : "(not saved yet)");
        }

        private void store() {
            saved.put(endA, posA);
            saved.put(endB, posB);
            saved.save();
        }

        private void send(double position) {
            target = Range.clip(position, 0.0, 1.0);
            commanded = true;
            if (servo != null) {
                servo.setPosition(target);
            }
        }
    }

    // ====================================================================================================

    /**
     * Plain PID controller. Call calculate(target, measured) once per loop; it returns a motor power.
     *
     *   P: pushes in proportion to the error (how far off we are)
     *   I: adds up error over time, to get rid of a small error that P alone leaves
     *   D: pushes against how fast the error is changing, to stop overshoot
     *
     * The integral is limited (integralLimit) so it cannot wind up while the motor is saturated or stalled,
     * and it resets whenever the error changes sign.
     */
    public static class PIDController {

        private double kP, kI, kD;
        private double integralLimit = 0.3;   // most power the I term alone may give

        private double integral = 0.0;
        private double lastError = 0.0;
        private boolean first = true;
        private final ElapsedTime timer = new ElapsedTime();

        public PIDController(double kP, double kI, double kD) {
            setGains(kP, kI, kD);
        }

        public void setGains(double kP, double kI, double kD) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
        }

        public void setIntegralLimit(double limit) {
            integralLimit = Math.abs(limit);
        }

        /** Forget the past (call when the controller starts running again after being off). */
        public void reset() {
            integral = 0.0;
            lastError = 0.0;
            first = true;
        }

        public double calculate(double target, double measured) {
            double error = target - measured;
            double dt = timer.seconds();
            timer.reset();

            if (first || dt <= 0.0 || dt > 0.5) {
                // first loop (or a long pause): no sensible dt, so no I or D this time
                first = false;
                lastError = error;
                return kP * error;
            }

            if (Math.signum(error) != Math.signum(lastError)) {
                integral = 0.0;   // crossed the target: drop the stored push so it does not overshoot
            }
            integral += error * dt;
            if (kI != 0.0) {
                double maxIntegral = integralLimit / Math.abs(kI);
                integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));
            }

            double derivative = (error - lastError) / dt;
            lastError = error;
            return kP * error + kI * integral + kD * derivative;
        }

        public double getLastError() {
            return lastError;
        }
    }

    // ====================================================================================================

    /**
     * A few named numbers kept in a small text file on the Control Hub, so values tuned on the robot
     * (servo positions, shot speeds) survive restarts and new code installs.
     *
     * File format: one "name value" pair per line.
     */
    public static class SavedNumbers {

        private final File file;
        private final Map<String, Double> values = new LinkedHashMap<>();
        private boolean loadedFromHub = false;

        public SavedNumbers(String fileName) {
            file = AppUtil.getInstance().getSettingsFile(fileName);
            try {
                if (file.exists()) {
                    for (String line : ReadWriteFile.readFile(file).split("\n")) {
                        String[] parts = line.trim().split("\\s+");
                        if (parts.length == 2) {
                            double v = Double.parseDouble(parts[1]);
                            if (!Double.isNaN(v) && !Double.isInfinite(v)) {
                                values.put(parts[0], v);
                            }
                        }
                    }
                    loadedFromHub = !values.isEmpty();
                }
            } catch (RuntimeException e) {
                values.clear();   // unreadable file: use the defaults; the next save writes a good one
            }
        }

        /** The saved value, or the fallback if nothing has been saved under that name. */
        public double get(String name, double fallback) {
            Double v = values.get(name);
            return v == null ? fallback : v;
        }

        public java.util.Set<String> names() {
            return values.keySet();
        }

        public boolean has(String name) {
            return values.containsKey(name);
        }

        /** True when the file existed and had something in it. */
        public boolean loadedFromHub() {
            return loadedFromHub;
        }

        /** Change a value in memory. Call save() to write it to the hub. */
        public void put(String name, double value) {
            values.put(name, value);
        }

        public void save() {
            StringBuilder sb = new StringBuilder();
            for (Map.Entry<String, Double> e : values.entrySet()) {
                sb.append(String.format(Locale.US, "%s %.10g%n", e.getKey(), e.getValue()));   // full precision (kv is ~0.0002)
            }
            // write a temporary file first, then swap it in, so a power cut mid-write cannot leave half a file
            File tmp = new File(file.getPath() + ".tmp");
            ReadWriteFile.writeFile(tmp, sb.toString());
            if (!tmp.renameTo(file)) {
                ReadWriteFile.writeFile(file, sb.toString());
                tmp.delete();
            }
            loadedFromHub = true;
        }
    }

    // ====================================================================================================

    /** Small gamepad helpers shared by the OpModes. */
    public static final class GamepadUtil {

        private GamepadUtil() {
        }

        /**
         * Throw away every button press made before START. The "WasPressed" flags stay set until they are read,
         * so a tap during INIT would otherwise fire (a shot, a ramp move, a save) on the first loop. Call in start().
         */
        public static void clearPresses(Gamepad... gamepads) {
            for (Gamepad g : gamepads) {
                g.aWasPressed();
                g.bWasPressed();
                g.xWasPressed();
                g.yWasPressed();
                g.leftBumperWasPressed();
                g.rightBumperWasPressed();
                g.dpadUpWasPressed();
                g.dpadDownWasPressed();
                g.dpadLeftWasPressed();
                g.dpadRightWasPressed();
                g.leftStickButtonWasPressed();
                g.rightStickButtonWasPressed();
                g.backWasPressed();
            }
        }
    }
}
