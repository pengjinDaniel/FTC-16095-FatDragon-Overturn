package org.firstinspires.ftc.teamcode.opmodes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;

@Autonomous(name = "red3tip", group = "Auto")
public class Red3Tip extends Blue3Tip {
    @Override
    protected Alliance getAlliance() {
        return Alliance.RED;
    }
}
