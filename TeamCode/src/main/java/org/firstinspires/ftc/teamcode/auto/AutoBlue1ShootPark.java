package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE, start 1: Shoot + Park. Where to put the robot and everything else: BiobuzzAuto / AutoPlanner. */
@Autonomous(name = "Start Pos 1 Shoot BLUE Auto", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp BLUE")
public class AutoBlue1ShootPark extends BiobuzzAuto {
    @Override
    protected boolean shoots() {
        return true;
    }

    @Override
    protected boolean red() {
        return false;
    }

    @Override
    protected boolean start2() {
        return false;
    }
}
