package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.Robot.Drivetrain;

/**
 * Wheel check: spins ONE drive wheel at a time so you can see that each configuration name is the
 * wheel you think it is, and that "forward" really is forward. Run it with the wheels off the ground.
 *
 * The buttons are laid out like the wheels on the robot, looking down from above with the front away from you:
 *
 *        X = front_left        Y = front_right
 *        A = back_left         B = back_right
 *
 * Hold a button: that wheel should turn so the robot would roll FORWARD.
 *   - A different wheel turns  -> the motor is in the wrong port, or named wrong in the configuration.
 *   - The right wheel turns backwards -> flip that wheel's direction at the top of Robot.java (Drivetrain).
 *
 * This uses the same names and directions as the real TeleOp, so once all four pass here, driving works.
 */
@TeleOp(name = "Wheel Test", group = "BIOBUZZ")
public class WheelTest extends OpMode {

    private static final double TEST_POWER = 0.3;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;

    @Override
    public void init() {
        frontLeft  = motor(Drivetrain.FRONT_LEFT_NAME);
        frontRight = motor(Drivetrain.FRONT_RIGHT_NAME);
        backLeft   = motor(Drivetrain.BACK_LEFT_NAME);
        backRight  = motor(Drivetrain.BACK_RIGHT_NAME);

        frontLeft.setDirection(Drivetrain.FRONT_LEFT_DIR);
        backLeft.setDirection(Drivetrain.BACK_LEFT_DIR);
        frontRight.setDirection(Drivetrain.FRONT_RIGHT_DIR);
        backRight.setDirection(Drivetrain.BACK_RIGHT_DIR);

        telemetry.addLine("Wheels OFF the ground. Hold X / Y / A / B to spin one wheel forward.");
    }

    @Override
    public void loop() {
        frontLeft.setPower(gamepad1.x ? TEST_POWER : 0);
        frontRight.setPower(gamepad1.y ? TEST_POWER : 0);
        backLeft.setPower(gamepad1.a ? TEST_POWER : 0);
        backRight.setPower(gamepad1.b ? TEST_POWER : 0);

        telemetry.addLine("X = front_left     Y = front_right");
        telemetry.addLine("A = back_left      B = back_right");
        telemetry.addLine("Each should spin as if the robot rolls FORWARD.");
        telemetry.addData("front_left",  "%s  encoder %d", gamepad1.x ? "ON" : "-", frontLeft.getCurrentPosition());
        telemetry.addData("front_right", "%s  encoder %d", gamepad1.y ? "ON" : "-", frontRight.getCurrentPosition());
        telemetry.addData("back_left",   "%s  encoder %d", gamepad1.a ? "ON" : "-", backLeft.getCurrentPosition());
        telemetry.addData("back_right",  "%s  encoder %d", gamepad1.b ? "ON" : "-", backRight.getCurrentPosition());
        telemetry.addData("left stick",  "x %.2f  y %.2f", gamepad1.left_stick_x, gamepad1.left_stick_y);
    }

    @Override
    public void stop() {
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
            if (m != null) {
                m.setPower(0);
            }
        }
    }

    private DcMotorEx motor(String name) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }
}
