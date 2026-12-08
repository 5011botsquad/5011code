package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, start 1: Park Only. Where to put the robot and everything else: BiobuzzAuto / AutoPlanner. */
@Autonomous(name = "Start Pos 1 Park Only RED Auto", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp RED")
public class AutoRed1ParkOnly extends BiobuzzAuto {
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
        return false;
    }
}
