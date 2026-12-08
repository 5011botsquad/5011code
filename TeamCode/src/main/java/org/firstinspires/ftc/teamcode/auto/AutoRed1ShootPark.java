package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED, start 1: Shoot + Park. Where to put the robot and everything else: BiobuzzAuto / AutoPlanner. */
@Autonomous(name = "Start Pos 1 Shoot RED Auto", group = "BIOBUZZ", preselectTeleOp = "BIOBUZZ TeleOp RED")
public class AutoRed1ShootPark extends BiobuzzAuto {
    @Override
    protected boolean shoots() {
        return true;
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
