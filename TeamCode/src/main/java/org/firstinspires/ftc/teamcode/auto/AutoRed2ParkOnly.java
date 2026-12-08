package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, start 2: Park Only. Where to put the robot and everything else: BiobuzzAuto / AutoPlanner. */
@Autonomous(name = "Start Pos 2 Park Only RED Auto", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp RED")
public class AutoRed2ParkOnly extends BiobuzzAuto {
    @Override
    protected boolean shoots() {
        return false;
    }

    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected boolean start2() {
        return true;
    }
}
