package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

@Autonomous(name = "red2tip", group = "Auto")
public class Red2Tip extends Blue2Tip {
    @Override
    protected Alliance getAlliance() {
        return Alliance.RED;
    }
}
