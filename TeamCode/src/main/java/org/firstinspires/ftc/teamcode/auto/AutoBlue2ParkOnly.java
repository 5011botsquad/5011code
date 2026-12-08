package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE, start 2: Park Only. Where to put the robot and everything else: BiobuzzAuto / AutoPlanner. */
@Autonomous(name = "Start Pos 2 Park Only BLUE Auto", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp BLUE")
public class AutoBlue2ParkOnly extends BiobuzzAuto {
    @Override
    protected boolean shoots() {
        return false;
    }

    @Override
    protected boolean red() {
        return false;
    }

    @Override
    protected boolean start2() {
        return true;
    }
}
