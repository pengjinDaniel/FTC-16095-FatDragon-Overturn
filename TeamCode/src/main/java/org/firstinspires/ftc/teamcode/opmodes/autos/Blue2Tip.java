package org.firstinspires.ftc.teamcode.opmodes.autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.vision.AutoHiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.vision.CellCluster;

@Autonomous(name = "blue 2 tip", group = "Auto")
public class Blue2Tip extends Blue3Tip {
    private final PoseFactory poseFactory = createPoseFactory();

    private final Pose start = poseFactory.of(87.4902, 133.0008, 90);
    private final Pose shoot1 = poseFactory.of(84.3341, 126.6758, 90);
    private final Pose garden = poseFactory.of(134.0557, 132.9627, 90);
    private final Pose shoot1ToGardenControl1 = poseFactory.of(136.3229, 96.621, 0);
    private final Pose shoot2 = poseFactory.of(90.0837, 24.2932, 285);
    private final Pose gardenToShoot2Control1 = poseFactory.of(111.7908, 117.8534, 0);
    private final Pose gardenToShoot2Control2 = poseFactory.of(116.2189, 10.2808, 0);
    private final Pose flower1 = poseFactory.of(94.7236, 9.1349, 270);
    private final Pose shoot3 = poseFactory.of(94.3686, 18.8441, 285);
    private final Pose flower2 = poseFactory.of(131.639, 94.5114, 0);
    private final Pose shoot3ToFlower2Control1 = poseFactory.of(124.869, 15.2136, 0);
    private final Pose shoot3ToFlower2Control2 = poseFactory.of(86.3283, 98.5428, 0);
    private final Pose shoot4 = poseFactory.of(102.8413, 26.4206, 315);
    private final Pose flower2ToShoot4Control1 = poseFactory.of(116.5161, 101.0709, 0);
    private final Pose prePark = poseFactory.of(132.5584, 79.1049, 180);
    private final Pose shoot4ToPreParkControl1 = poseFactory.of(109.0993, 67.2065, 0);
    private final Pose shoot4ToPreParkControl2 = poseFactory.of(121.0132, 80.5014, 0);
    private final Pose park = poseFactory.of(132.8911, 46.6309, 180);

    @Override
    Pose startingPose() {
        return start;
    }

    @Override
    Command autoRoutine() {
        AutoHiveTarget opposite = hiveTarget(CellCluster.BLUE_OPPOSITE_AUDIENCE);
        AutoHiveTarget audience = hiveTarget(CellCluster.BLUE_AUDIENCE);
        return new SequentialCommandGroup(
                approachShot(followPath("startToShoot1", startToShoot1()), shoot1, opposite),
                shoot(opposite),
                collectDuring(followPath("shoot1ToGarden", shoot1ToGarden())),
                approachShot(collectDuring(followPath("gardenToShoot2", gardenToShoot2())), shoot2, audience),
                shoot(audience, this::deployFlower),
                collectDuring(followPath("shoot2ToFlower1", shoot2ToFlower1())),
                approachShot(collectDuring(followPath("flower1ToShoot3", flower1ToShoot3())), shoot3, audience),
                shoot(audience),
                collectDuring(followPath("shoot3ToFlower2", shoot3ToFlower2())),
                approachShot(collectDuring(followPath("flower2ToShoot4", flower2ToShoot4())), shoot4, audience),
                shoot(audience, intake::raiseFlower),
                followPath("shoot4ToPrePark", shoot4ToPrePark()).beforeStarting(() -> {
                    intake.raiseFlower();
                    intake.updateShotFeed(false);
                }),
                followPath("preParkToPark", preParkToPark()));
    }

    @Override
    public Path startToShoot1() {
        return line(start, shoot1).linear(start, shoot1);
    }

    private Path shoot1ToGarden() {
        return curve(shoot1, shoot1ToGardenControl1, garden).linear(shoot1, garden);
    }

    private Path gardenToShoot2() {
        return curve(garden, gardenToShoot2Control1, gardenToShoot2Control2, shoot2).linear(garden, shoot2);
    }

    private Path shoot2ToFlower1() {
        return line(shoot2, flower1).linear(shoot2, flower1);
    }

    private Path flower1ToShoot3() {
        return line(flower1, shoot3).linear(flower1, shoot3);
    }

    private Path shoot3ToFlower2() {
        return curve(shoot3, shoot3ToFlower2Control1, shoot3ToFlower2Control2, flower2)
                .heading(Interpolator.piecewise()
                        .until(0.4013, Interpolator.linear(shoot3, flower2))
                        .until(1, Interpolator.constant(flower2)));
    }

    private Path flower2ToShoot4() {
        return curve(flower2, flower2ToShoot4Control1, shoot4).linear(flower2, shoot4);
    }

    private Path shoot4ToPrePark() {
        return curve(shoot4, shoot4ToPreParkControl1, shoot4ToPreParkControl2, prePark)
                .heading(Interpolator.piecewise()
                        .until(0.901, Interpolator.linear(shoot4, prePark))
                        .until(1, Interpolator.constant(prePark)));
    }

    private Path preParkToPark() {
        return line(prePark, park).linear(prePark, park);
    }
}
