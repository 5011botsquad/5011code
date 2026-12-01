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
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;
import java.io.File;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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
    /** Limelight on the turret: finds the HIVE's CELL for auto-aim and the auto shot speed. */
    public final Vision vision;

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
        shooter = new Shooter(intake, transfer, indexer, flywheel, hood);
        vision = new Vision(hardwareMap);
    }

    /** Below this the hub can brown out under load: swap the battery. */
    public static final double LOW_BATTERY_VOLTS = 11.5;
    private double volts = 12.0;

    /** Call FIRST in every loop: reads the odometry and the battery once, for everything that loop. */
    public void readSensors() {
        odometry.update();
        if (battery != null) {
            volts = battery.getVoltage();
        }
        flywheel.setBatteryVolts(volts);
        vision.update(turret.getAngleDeg());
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
        shooter.stop();
        drivetrain.stop();
        intake.stop();
        transfer.stop();
        flywheel.stop();
        turret.stop();
        vision.stop();
    }

    public void addTelemetry(Telemetry telemetry) {
        shooter.addTelemetry(telemetry);
        drivetrain.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        transfer.addTelemetry(telemetry);
        indexer.addTelemetry(telemetry);
        flywheel.addTelemetry(telemetry);
        hood.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);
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
            forward = shape(forward);
            strafe  = shape(strafe) * STRAFE_SCALE;
            turn    = shape(turn) * TURN_SCALE;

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
     * Configuration name "transfer" (Expansion Hub, motor port 2).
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
         * NOT CHECKED ON THE ROBOT YET: push the robot forward by hand and x should go UP; push it to the
         * left and y should go UP. Whichever goes down instead, change that one to REVERSED.
         */
        public static final GoBildaPinpointDriver.EncoderDirection X_DIRECTION =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;
        public static final GoBildaPinpointDriver.EncoderDirection Y_DIRECTION =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;

        private final GoBildaPinpointDriver pinpoint;   // null when "odom" is not configured

        public Odometry(HardwareMap hardwareMap) {
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, DEVICE_NAME);
            if (pinpoint == null) {
                return;
            }
            pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
            pinpoint.setEncoderResolution(POD_TYPE);
            pinpoint.setEncoderDirections(X_DIRECTION, Y_DIRECTION);
            // Zeroes position and recalibrates the IMU (takes about a quarter of a second).
            // THE ROBOT MUST BE STILL when INIT is pressed.
            pinpoint.resetPosAndIMU();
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
        }

        /** Raise the ramp to its resting position above the intake. */
        public void rest() {
            servo.goToB();
            lastAction = "REST";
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
     * Shooter hood: goBILDA 300 deg torque servo on the left side plate, 24 T herringbone pinion on the sector
     * printed into the moving hood (6.04 : 1, so the hood's 28 deg are 169 deg of the servo). Configuration name "hood".
     *
     * Hood angle in degrees, as in the CAD: STEEP_DEG (4) = ball leaves at 86 deg (close shots);
     * FLAT_DEG (32) = ball leaves at 58 deg (long shots). Both ends have hard stops; the two ends are calibrated
     * just off those stops ("Servo Calibration"), and the hood is never sent past them.
     */
    public static class Hood {

        public static final String SERVO_NAME = "hood";
        public static final double STEEP_DEG = 4.0, FLAT_DEG = 32.0;
        public static final double SERVO_TRAVEL_DEG = 169.0;

        public final CalibratedServo servo;

        public Hood(HardwareMap hardwareMap) {
            servo = new CalibratedServo(hardwareMap, SERVO_NAME, "STEEP", "FLAT", SERVO_TRAVEL_DEG);
        }

        public boolean isPresent() {
            return servo.isPresent();
        }

        /** Set the hood angle (degrees, STEEP_DEG .. FLAT_DEG). Does nothing until calibrated. */
        public void setAngle(double deg) {
            servo.goToFraction((Range.clip(deg, STEEP_DEG, FLAT_DEG) - STEEP_DEG) / (FLAT_DEG - STEEP_DEG));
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
        public static final double KP = 0.02, KI = 0.002, KD = 0.0008;
        /** Small push that just overcomes friction, added in the direction of the error. */
        public static final double KS = 0.04;
        /** Closer than this, the motor is left off (stops buzzing on the backlash). */
        public static final double TOLERANCE_DEG = 0.5;
        public static final double MAX_POWER = 0.9;

        // ---- stall protection ----
        public static final double STALL_POWER = 0.4, STALL_SPEED_DEG_S = 5.0, STALL_TIME = 0.5;

        private final DcMotorEx motor;
        private final PIDController pid = new PIDController(KP, KI, KD);
        private final ElapsedTime stallTimer = new ElapsedTime();
        private final ElapsedTime speedTimer = new ElapsedTime();
        private double targetDeg = 0.0;
        private double angleDeg = 0.0, lastAngleDeg = 0.0, speedDegS = 0.0;
        private double lastPower = 0.0;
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
            targetDeg = best;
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

            if (stalled && Math.abs(targetDeg - stalledTarget) > 2.0) {
                stalled = false;       // a new target: try again
                pid.reset();
            }

            double error = targetDeg - angleDeg;
            double power;
            if (stalled || Math.abs(error) < TOLERANCE_DEG) {
                power = 0.0;
                pid.reset();
            } else {
                power = pid.calculate(targetDeg, angleDeg) + Math.copySign(KS, error);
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
                    atLimit() ? "  AT LIMIT" : "", stalled ? "  STALLED (move the target to retry)" : "");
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
        public static final double ENCODER_SIGN = -1.0;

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
        public static final double KP = 0.0015;

        private final DcMotorEx motor;
        private final ElapsedTime faultTimer = new ElapsedTime();
        private final ElapsedTime loopTimer = new ElapsedTime();
        private boolean encoderFault = false;
        private double volts = NOMINAL_VOLTS;
        private double targetRpm = 0.0;
        private double rpm = 0.0;
        private double lastPower = 0.0;
        private final SavedNumbers saved = new SavedNumbers("flywheel_ff.txt");
        private double ffKs, ffKv;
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
                faultTimer.reset();
            } else {
                double fb = encoderFault ? 0.0 : KP * (targetRpm - rpm);   // encoder fault: feed-forward only
                double feedForward = (ffKs + ffKv * targetRpm) * NOMINAL_VOLTS / volts;
                // never drive the wheel backwards to slow it: just let it coast down
                lastPower = Math.min(Range.clip(feedForward + fb, 0.0, 1.0), previous + MAX_POWER_RISE_PER_S * dt);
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

        public double getRpm() {
            return rpm;
        }

        /** True when the wheel is on and close enough to its target speed to shoot. */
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
            telemetry.addData("flywheel", "%s  target %.0f  actual %.0f rpm  power %.2f",
                    targetRpm <= 0 ? "off" : atSpeed() ? "READY" : "spinning up", targetRpm, rpm, lastPower);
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
     */
    public static class Shooter {

        // ---- shot timing, seconds ----
        /** Transfer runs backwards this long to take the balls' push off the paddle so it swings freely. */
        public static final double PUSH_DOWN_TIME = 0.15;
        public static final double PUSH_DOWN_POWER = 0.4;
        /** Paddle swing time (43 deg on the 300 deg torque servo) before the transfer feeds. */
        public static final double OPEN_TIME = 0.20;
        /** Transfer feeds this long with the indexer open: long enough for all 4 balls. */
        public static final double FEED_TIME = 1.20;
        /** After feeding (or a cancel), the transfer backs off this long before the paddle closes. */
        public static final double CLEAR_TIME = 0.20;
        /** Give up waiting for the flywheel after this long and shoot anyway (weak battery). */
        public static final double SPIN_UP_TIMEOUT = 2.5;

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
        private boolean flywheelOn = false;
        private boolean shootRequested = false;
        private boolean offAfterShot = false;
        private double shotRpm = 0.0, shotHood = 0.0;   // locked at the start of a shot
        private double feedStartRpm = 0.0;
        private double compDeg = 0.0;
        private int shotsFired = 0;
        private String note = "";

        public Shooter(Intake intake, Transfer transfer, Indexer indexer, Flywheel flywheel, Hood hood) {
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
        public void cancel() {
            shootRequested = false;
            if (state == State.OPEN || state == State.FEED) {
                state = State.CLEAR;
                timer.reset();
                note = "shot cancelled";
            } else if (state == State.SPIN_UP || state == State.PUSH_DOWN) {
                state = State.IDLE;
                note = "shot cancelled";
            }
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
            if (pushDown) {
                cancel();
            }
            if (shootRequested && state == State.IDLE) {
                shootRequested = false;
                flywheelOn = true;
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
            double useRpm = active ? shotRpm : rpm;
            double useHood = active ? shotHood : hoodDeg;
            // the target is set BEFORE checking atSpeed(), so it never compares against an old target
            flywheel.setRpm(flywheelOn ? useRpm : 0.0);

            // ---- sequence ----
            switch (state) {
                case SPIN_UP:
                    if (flywheel.atSpeed() || !flywheel.isPresent() || timer.seconds() > SPIN_UP_TIMEOUT) {
                        if (flywheel.isPresent() && !flywheel.atSpeed()) {
                            note = flywheel.hasEncoderFault() ? "shot with flywheel encoder fault" : "shot before full speed";
                        }
                        state = State.PUSH_DOWN;
                        timer.reset();
                    }
                    break;
                case PUSH_DOWN:
                    if (timer.seconds() > PUSH_DOWN_TIME) {
                        indexer.open();
                        state = State.OPEN;
                        timer.reset();
                    }
                    break;
                case OPEN:
                    if (timer.seconds() > OPEN_TIME) {
                        state = State.FEED;
                        timer.reset();
                        feedStartRpm = flywheel.getRpm();
                        comp.reset();
                    }
                    break;
                case FEED:
                    if (timer.seconds() > FEED_TIME) {
                        state = State.CLEAR;
                        timer.reset();
                        shotsFired++;
                    }
                    break;
                case CLEAR:
                    if (timer.seconds() > CLEAR_TIME) {
                        state = State.IDLE;
                        if (offAfterShot) {
                            flywheelOn = false;
                            offAfterShot = false;
                        }
                    }
                    break;
                default:
                    break;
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
            } else if (state == State.OPEN) {
                transfer.stop();
                intake.setPower(manual);
            } else if (state == State.FEED) {
                transfer.up();
                intake.setPower(Math.max(manual, 0.0));   // keep pulling in if the driver is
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
        }

        public void addTelemetry(Telemetry telemetry) {
            telemetry.addData("shooter", "%s  flywheel %s  hood comp +%.1f deg  shots %d  %s",
                    state, isFlywheelOn() ? "ON" : "off", compDeg, shotsFired, note);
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
        /** Limelight elevation (deg) seen from each shot's spot, taught with Shot Test. NaN = not taught yet. */
        private final double[] elev = new double[NAMES.length];
        private int index = 1;   // start on MID

        public ShotPresets() {
            for (int i = 0; i < NAMES.length; i++) {
                rpm[i] = saved.get("rpm_" + i, DEFAULT_RPM[i]);
                hood[i] = saved.get("hood_" + i, DEFAULT_HOOD[i]);
                elev[i] = saved.get("elev_" + i, Double.NaN);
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

        // ---- AUTO shot from the Limelight ----
        // Shot Test, at each of the CLOSE / MID / FAR spots: Back + Y stores the CELL's elevation seen from there.
        // With two or more stored, the TeleOp's auto-aim picks the flywheel speed and hood by straight-line
        // interpolation between them (and holds the nearest one past the ends).

        /** Store the Limelight elevation seen from shot i's spot and save it on the hub. */
        public void saveElevation(int i, double elevationDeg) {
            elev[i] = elevationDeg;
            saved.put("elev_" + i, elevationDeg);
            saved.save();
        }

        public double elevation(int i) {
            return elev[i];
        }

        /** True once at least two shots have a stored elevation. */
        public boolean hasAutoTable() {
            int n = 0;
            for (double e : elev) {
                if (!Double.isNaN(e)) n++;
            }
            return n >= 2;
        }

        public double autoRpm(double elevationDeg) {
            return interpolate(elevationDeg, rpm);
        }

        public double autoHood(double elevationDeg) {
            return interpolate(elevationDeg, hood);
        }

        private double interpolate(double e, double[] value) {
            // the taught points, in order of elevation
            int n = 0;
            int[] order = new int[NAMES.length];
            for (int i = 0; i < NAMES.length; i++) {
                if (!Double.isNaN(elev[i])) order[n++] = i;
            }
            if (n == 0) return value[index];
            for (int a = 1; a < n; a++) {
                for (int b = a; b > 0 && elev[order[b]] < elev[order[b - 1]]; b--) {
                    int t = order[b]; order[b] = order[b - 1]; order[b - 1] = t;
                }
            }
            if (e <= elev[order[0]]) return value[order[0]];
            if (e >= elev[order[n - 1]]) return value[order[n - 1]];
            for (int k = 1; k < n; k++) {
                int lo = order[k - 1], hi = order[k];
                if (e <= elev[hi]) {
                    double span = elev[hi] - elev[lo];
                    double t = span < 1e-6 ? 0.0 : (e - elev[lo]) / span;
                    return value[lo] + t * (value[hi] - value[lo]);
                }
            }
            return value[order[n - 1]];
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
        public static final double RANGE_DEG = 300.0;
        /** Calibration nudge speed at full stick, position units per second (0.10 = 30 deg/s). */
        public static final double NUDGE_RATE = 0.10;

        private final String name, endA, endB;
        private final ServoImplEx servo;
        private final SavedNumbers saved;
        private double posA, posB;
        private double target = 0.5;
        private boolean commanded = false;

        /**
         * @param travelDeg servo degrees between the two ends (from the CAD), only used for the starting guesses
         */
        public CalibratedServo(HardwareMap hardwareMap, String configName, String endA, String endB, double travelDeg) {
            this.name = configName;
            this.endA = endA;
            this.endB = endB;
            servo = hardwareMap.tryGet(ServoImplEx.class, configName);
            if (servo != null) {
                servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
            saved = new SavedNumbers(configName + "_ends.txt");
            double half = travelDeg / RANGE_DEG / 2.0;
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
            send(target + Range.clip(direction, -1.0, 1.0) * NUDGE_RATE * seconds);
        }

        /** Small calibrated nudge (inside the saved ends) for the TeleOp's fine adjustment. */
        public void nudgeWithinEnds(double direction, double seconds) {
            if (isCalibrated()) {
                double lo = Math.min(posA, posB), hi = Math.max(posA, posB);
                send(Range.clip(target + direction * NUDGE_RATE * 0.3 * seconds, lo, hi));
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
                    target, target * RANGE_DEG, endA, posA, endB, posB,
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

    // ====================================================================================================

    /**
     * Limelight 3A on the turret (it turns with the shooter). Configuration name "limelight"
     * (in the configuration: Ethernet / USB device "Limelight3A").
     *
     * LIMELIGHT WEB UI (http://limelight.local:5801), one time:
     *   - pipeline 0 = AprilTag (Fiducial Markers), family 36h11, ID filter 30 .. 45;
     *   - camera mounted landscape, right side up. Pose numbers (only used by MegaTag, not by this code):
     *     forward 0.146 m, side 0, up 0.355 m, roll 0, pitch 45, yaw 0 (turret straight ahead).
     *
     * What it does: finds the AprilTags under the HIVE's CELLS (4 tags per CELL, BIOBUZZ manual 9.9) and reports the
     * TRUE direction to the CELL, corrected for the camera's 45 deg tilt:
     *   - aimTurretDeg(): the turret angle that points the shot at the CELL. Uses the turret angle at the moment the
     *     picture was taken (not now), so a moving turret does not overshoot;
     *   - getElevationDeg(): how high the CELL looks above level. Closer = higher. ShotPresets turns this into a
     *     flywheel speed + hood angle (the numbers are taught on the field with Shot Test, see ShotPresets).
     *
     * Two CELLS of one HIVE can be in view: the UPWARD one (the one that scores) is the higher one, so the CELL
     * with the biggest elevation is used. Pick which HIVE's tags to use (RED / BLUE / ANY) with X during INIT
     * of the TeleOp; it is remembered.
     *
     * Optional: if "limelight" is not in the configuration, hasTarget() is always false and the robot works as before.
     */
    public static class Vision {

        public static final String NAME = "limelight";
        public static final int APRILTAG_PIPELINE = 0;
        /** BIOBUZZ tags: red 30-33 / 34-37, blue 38-41 / 42-45 (manual 9.9). Four per CELL. */
        public static final int FIRST_TAG = 30, LAST_TAG = 45, TAGS_PER_CELL = 4;
        /** Camera tilt up from level, degrees (CAD: Limelight_Bracket, 45). */
        public static final double CAMERA_PITCH_DEG = 45.0;
        /** Camera lens height above the tiles and its distance in front of the turret axis, metres (CAD). */
        public static final double CAMERA_HEIGHT_M = 0.355, CAMERA_AHEAD_OF_TURRET_M = 0.103;
        /**
         * Height of the upward CELL's AprilTags above the tiles, metres. ESTIMATE from the manual's figures
         * (opening centre 1.51 m, CELL 0.306 deep, tilted 30 deg); only used for the distance shown on the
         * driver station. Measure it on a real field and correct it.
         */
        public static final double TAG_HEIGHT_M = 1.36;
        /** A sighting older than this is dropped (target lost), milliseconds. */
        public static final long MAX_AGE_MS = 250;

        public enum Hive { ANY, RED, BLUE }

        private final Limelight3A limelight;
        private final SavedNumbers saved = new SavedNumbers("vision.txt");
        private Hive hive;

        private boolean seen = false;
        private double azimuthDeg = 0.0, elevationDeg = 0.0, turretAtCaptureDeg = 0.0;
        private int tagCount = 0, cell = -1;
        private long seenAtMs = 0;
        private double lastFrame = -1.0;

        // turret angle history, so the aim uses where the turret pointed when the picture was taken
        private static final int HISTORY = 64;
        private final long[] histMs = new long[HISTORY];
        private final double[] histDeg = new double[HISTORY];
        private int histNext = 0, histCount = 0;

        public Vision(HardwareMap hardwareMap) {
            int h = (int) saved.get("hive", 0);
            hive = Hive.values()[Range.clip(h, 0, Hive.values().length - 1)];
            limelight = hardwareMap.tryGet(Limelight3A.class, NAME);
            if (limelight != null) {
                limelight.pipelineSwitch(APRILTAG_PIPELINE);
                limelight.setPollRateHz(100);
                limelight.start();
            }
        }

        public boolean isPresent() {
            return limelight != null;
        }

        public Hive getHive() {
            return hive;
        }

        /** ANY -> RED -> BLUE -> ANY, saved on the hub. */
        public void nextHive() {
            hive = Hive.values()[(hive.ordinal() + 1) % Hive.values().length];
            saved.put("hive", hive.ordinal());
            saved.save();
        }

        /** Call once per loop (Robot.readSensors does) with the turret's measured angle. */
        public void update(double turretDegNow) {
            long now = System.currentTimeMillis();
            histMs[histNext] = now;
            histDeg[histNext] = turretDegNow;
            histNext = (histNext + 1) % HISTORY;
            histCount = Math.min(histCount + 1, HISTORY);
            if (limelight == null) {
                return;
            }
            LLResult r = limelight.getLatestResult();
            if (r != null && r.isValid() && r.getTimestamp() != lastFrame) {
                lastFrame = r.getTimestamp();
                pickCell(r);
                if (cell >= 0) {
                    long captureMs = r.getControlHubTimeStamp() - (long) (r.getCaptureLatency() + r.getTargetingLatency());
                    turretAtCaptureDeg = turretAt(captureMs);
                    seenAtMs = r.getControlHubTimeStamp();
                    seen = true;
                }
            }
            if (now - seenAtMs > MAX_AGE_MS) {
                seen = false;
            }
        }

        /** Averages the tags of each allowed CELL; keeps the CELL that looks highest (the upward one). */
        private void pickCell(LLResult r) {
            int cells = (LAST_TAG - FIRST_TAG + 1) / TAGS_PER_CELL;
            double[] sx = new double[cells], sy = new double[cells];
            int[] n = new int[cells];
            List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
            if (tags != null) {
                for (LLResultTypes.FiducialResult t : tags) {
                    int id = t.getFiducialId();
                    if (id < FIRST_TAG || id > LAST_TAG) continue;
                    int c = (id - FIRST_TAG) / TAGS_PER_CELL;
                    boolean red = c < 2;
                    if (hive == Hive.RED && !red || hive == Hive.BLUE && red) continue;
                    sx[c] += t.getTargetXDegreesNoCrosshair();
                    sy[c] += t.getTargetYDegreesNoCrosshair();
                    n[c]++;
                }
            }
            int best = -1;
            double bestElev = -1e9, bestAz = 0.0;
            for (int c = 0; c < cells; c++) {
                if (n[c] == 0) continue;
                double[] ae = trueAngles(sx[c] / n[c], sy[c] / n[c]);
                if (ae[1] > bestElev) {
                    best = c;
                    bestAz = ae[0];
                    bestElev = ae[1];
                }
            }
            cell = best;
            if (best >= 0) {
                azimuthDeg = bestAz;
                elevationDeg = bestElev;
                tagCount = n[best];
            }
        }

        /**
         * Camera angles (tx right, ty up, in the tilted camera's view) -> {azimuth LEFT of the turret's centre line,
         * elevation above level}, both degrees. Needed because the camera looks 45 deg up: there, 10 deg of tx is
         * about 15 deg of real turn.
         */
        static double[] trueAngles(double txDeg, double tyDeg) {
            double p = Math.toRadians(CAMERA_PITCH_DEG);
            double left = -Math.tan(Math.toRadians(txDeg)), up = Math.tan(Math.toRadians(tyDeg));
            double f = Math.cos(p) - up * Math.sin(p);
            double u = Math.sin(p) + up * Math.cos(p);
            return new double[]{Math.toDegrees(Math.atan2(left, f)), Math.toDegrees(Math.atan2(u, Math.hypot(f, left)))};
        }

        private double turretAt(long ms) {
            double best = histDeg[(histNext - 1 + HISTORY) % HISTORY];
            long bestErr = Long.MAX_VALUE;
            for (int i = 0; i < histCount; i++) {
                long err = Math.abs(histMs[i] - ms);
                if (err < bestErr) {
                    bestErr = err;
                    best = histDeg[i];
                }
            }
            return best;
        }

        /** True while a CELL of the chosen HIVE was seen in the last MAX_AGE_MS. */
        public boolean hasTarget() {
            return seen;
        }

        /** Turret angle (degrees, + = left) that points the shot at the CELL. Only meaningful when hasTarget(). */
        public double aimTurretDeg() {
            return turretAtCaptureDeg + azimuthDeg;
        }

        /** How far the CELL is off the turret's centre line in the last picture, degrees (+ = left). */
        public double getAzimuthDeg() {
            return azimuthDeg;
        }

        /** How high the CELL's tags look above level, degrees. Closer = higher. */
        public double getElevationDeg() {
            return elevationDeg;
        }

        /** ESTIMATE: level distance from the turret axis to under the tags, metres (uses TAG_HEIGHT_M). */
        public double distanceM() {
            double e = Math.toRadians(Math.max(elevationDeg, 1.0));
            return (TAG_HEIGHT_M - CAMERA_HEIGHT_M) / Math.tan(e) + CAMERA_AHEAD_OF_TURRET_M;
        }

        public void stop() {
            if (limelight != null) {
                limelight.stop();
            }
        }

        public void addTelemetry(Telemetry telemetry) {
            if (limelight == null) {
                telemetry.addData("limelight", "not in the configuration (name it \"%s\")", NAME);
                return;
            }
            if (!seen) {
                telemetry.addData("limelight", "%s HIVE: no CELL in view", hive);
                return;
            }
            String[] cellNames = {"red far", "red audience", "blue audience", "blue far"};
            telemetry.addData("limelight", "%s CELL (%d tags)  %+.1f deg  elevation %.1f deg  ~%.2f m",
                    cellNames[cell], tagCount, azimuthDeg, elevationDeg, distanceM());
        }
    }
}
