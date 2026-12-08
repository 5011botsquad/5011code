package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** The TeleOp for the BLUE alliance (everything is in AutoShotTest). Starts in MANUAL; X = auto shooting. */
@TeleOp(name = "BIOBUZZ TeleOp BLUE", group = "BIOBUZZ")
public class TeleOpBlue extends AutoShotTest {
    @Override
    protected boolean red() {
        return false;
    }
}
