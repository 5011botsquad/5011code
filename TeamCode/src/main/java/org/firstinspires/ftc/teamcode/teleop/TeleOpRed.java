package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** The TeleOp for the RED alliance (everything is in AutoShotTest). Starts in MANUAL; X = auto shooting. */
@TeleOp(name = "BIOBUZZ TeleOp RED", group = "BIOBUZZ")
public class TeleOpRed extends AutoShotTest {
    @Override
    protected boolean red() {
        return true;
    }
}
