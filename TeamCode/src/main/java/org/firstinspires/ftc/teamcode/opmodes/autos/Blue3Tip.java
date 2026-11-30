package org.firstinspires.ftc.teamcode.opmodes.autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.FunctionalCommand;
import com.arcrobotics.ftclib.command.ParallelDeadlineGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.commands.AutoShootCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.transit.Transit;
import org.firstinspires.ftc.teamcode.subsystems.vision.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.vision.AutoHiveTarget;
import org.firstinspires.ftc.teamcode.subsystems.vision.CellCluster;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

@Autonomous(name = "blue3tip", group = "Auto")
public class Blue3Tip extends CommandOpMode {
    private static final double VISUALIZER_FIELD_CENTER_INCHES = 70.75;
    private static final long SHOT_DURATION_MS = 900;
    private static final long SHOT_TIMEOUT_MS = 4000;
    private static final long GARDEN_TIMEOUT_MS = 2500;
    private static final long FLOWER_WAIT_MS = 1000;
    private static final long FLOWER_1_TIMEOUT_MS = 3000;
    private static final long FLOWER_2_TIMEOUT_MS = 2500;
    private static final long PINPOINT_BAD_READ_HOLD_NANOS = 100_000_000L;

    private Follower follower;
    Intake intake;
    private Shooter shooter;
    private Transit transit;
    private Vision vision;
    private GoBildaPinpointDriver pinpoint;
    private CachedPinpointLocalizer localizer;
    private String activePath = "INIT";

    private final PoseFactory poseFactory = createPoseFactory();

    private final Pose start = poseFactory.of(86.5166, 133.1205, 90);
    private final Pose startToShoot1 = poseFactory.of(84.4271, 120.455, 90);
    private final Pose shoot1ToGardenStart = poseFactory.of(84.4271, 120.455, 90);
    private final Pose shoot1ToGarden = poseFactory.of(135.7723, 132.6747, 90);
    private final Pose shoot1ToGardenControl1 = poseFactory.of(128.4705, 102.3393, 0);
    private final Pose gardenToShoot2Start = poseFactory.of(135.7723, 132.6747, 90);
    private final Pose gardenToShoot2 = poseFactory.of(98.5595, 26.9752, 300);
    private final Pose gardenToShoot2Control1 = poseFactory.of(99.707, 119.3965, 0);
    private final Pose gardenToShoot2Control2 = poseFactory.of(117.334, 25.885, 0);
    private final Pose shoot2ToPreloadStart = poseFactory.of(98.5595, 26.9752, 305);
    private final Pose shoot2ToPreload = poseFactory.of(133.9056, 38.6217, 90);
    private final Pose shoot2ToPreloadControl1 = poseFactory.of(126.3745, 6.1814, 0);
    private final Pose preloadToShoot3Start = poseFactory.of(133.9056, 38.6217, 90);
    private final Pose preloadToShoot3 = poseFactory.of(98.3782, 27.3053, 305);
    private final Pose shoot3ToFlower1 = poseFactory.of(95.1358, 11.3794, -90);
    private final Pose shoot3ToFlower1Control1 = poseFactory.of(92.1345, 39.6896, 0);
    private final Pose shoot3ToFlower1Control2 = poseFactory.of(94.2048, 23.6568, 0);
    private final Pose shoot3ToFlower1Segment1Start = poseFactory.of(95.1358, 11.3794, 305);
    private final Pose shoot3ToFlower1Segment1End = poseFactory.of(95.1358, 11.3794, 270);
    private final Pose shoot3ToFlower1Segment2Heading = poseFactory.of(95.1358, 11.3794, -90);
    private final Pose flower1ToShoot4 = poseFactory.of(84.4195, 120.1684, 90);
    private final Pose flower1ToShoot4Control1 = poseFactory.of(66.3753, 69.2657, 0);
    private final Pose flower1ToShoot4Segment1Heading = poseFactory.of(84.4195, 120.1684, 270);
    private final Pose flower1ToShoot4Segment2Start = poseFactory.of(84.4195, 120.1684, 270);
    private final Pose flower1ToShoot4Segment2End = poseFactory.of(84.4195, 120.1684, 90);
    private final Pose shoot4ToFlower2 = poseFactory.of(132.677, 94.5071, 0);
    private final Pose shoot4ToFlower2Control1 = poseFactory.of(106.4634, 88.5749, 0);
    private final Pose shoot4ToFlower2Segment1Start = poseFactory.of(132.677, 94.5071, 90);
    private final Pose shoot4ToFlower2Segment1End = poseFactory.of(132.677, 94.5071, 0);
    private final Pose shoot4ToFlower2Segment2Heading = poseFactory.of(132.677, 94.5071, 0);
    private final Pose flower2ToShoot5Start = poseFactory.of(132.677, 94.5071, 0);
    private final Pose flower2ToShoot5 = poseFactory.of(110.1352, 117.1652, 50);
    private final Pose flower2ToShoot5Control1 = poseFactory.of(99.124, 90.5364, 0);
    private final Pose shoot5ToPark = poseFactory.of(133.0037, 47.0851, 180);
    private final Pose shoot5ToParkControl1 = poseFactory.of(132.6207, 74.5758, 0);
    private final Pose shoot5ToParkSegment1Start = poseFactory.of(133.0037, 47.0851, 50);
    private final Pose shoot5ToParkSegment1End = poseFactory.of(133.0037, 47.0851, 180);
    private final Pose shoot5ToParkSegment2Heading = poseFactory.of(133.0037, 47.0851, 180);



    protected Alliance getAlliance() {
        return Alliance.BLUE;
    }

    PoseFactory createPoseFactory() {
        PoseFactory factory = PoseFactory.degrees();
        return getAlliance() == Alliance.RED
                ? factory.mirrorAroundPoint(VISUALIZER_FIELD_CENTER_INCHES, VISUALIZER_FIELD_CENTER_INCHES)
                : factory;
    }

    Pose startingPose() {
        return start;
    }

    AutoHiveTarget hiveTarget(CellCluster cluster) {
        if (getAlliance() == Alliance.RED) {
            // A half-turn swaps the audience and opposite-audience CELLs.
            if (cluster == CellCluster.BLUE_AUDIENCE) cluster = CellCluster.RED_OPPOSITE_AUDIENCE;
            else if (cluster == CellCluster.BLUE_OPPOSITE_AUDIENCE) cluster = CellCluster.RED_AUDIENCE;
        }
        return new AutoHiveTarget(vision, cluster, Blue3Tip::toCellFieldPose);
    }

    Command autoRoutine() {
        AutoHiveTarget audience = hiveTarget(CellCluster.BLUE_AUDIENCE);
        AutoHiveTarget opposite = hiveTarget(CellCluster.BLUE_OPPOSITE_AUDIENCE);
        return new SequentialCommandGroup(
                approachShot(followPath("startToShoot1", startToShoot1()), startToShoot1, opposite),
                shoot(opposite),
                followPath("shoot1ToGarden", shoot1ToGarden())
                        .withTimeout(GARDEN_TIMEOUT_MS)
                        .beforeStarting(this::requestCollection),
                approachShot(followPath("gardenToShoot2", gardenToShoot2()), gardenToShoot2, audience),
                shoot(audience),
                followPath("shoot2ToPreload", shoot2ToPreload()).beforeStarting(this::requestCollection),
                approachShot(followPath("preloadToShoot3", preloadToShoot3()), preloadToShoot3, audience),
                shoot(audience, this::deployFlower),
                followPath("shoot3ToFlower1", shoot3ToFlower1(), FLOWER_WAIT_MS)
                        .withTimeout(FLOWER_1_TIMEOUT_MS)
                        .beforeStarting(this::requestCollection),
                approachShot(followPath("flower1ToShoot4", flower1ToShoot4()), flower1ToShoot4, opposite),
                shoot(opposite),
                followPath("shoot4ToFlower2", shoot4ToFlower2(), FLOWER_WAIT_MS)
                        .withTimeout(FLOWER_2_TIMEOUT_MS)
                        .beforeStarting(this::requestCollection),
                approachShot(followPath("flower2ToShoot5", flower2ToShoot5()), flower2ToShoot5, opposite),
                shoot(opposite),
                followPath("shoot5ToPark", shoot5ToPark()).beforeStarting(intake::raiseFlower));
    }

    @Override
    public void initialize() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        localizer = new CachedPinpointLocalizer(new PinpointLocalizer(hardwareMap, Constants.localizerConfig), pinpoint);
        follower = new Follower(localizer, new Mecanum(hardwareMap, Constants.drivetrainConfig),
                Constants.createAlgorithm());
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        transit = new Transit(hardwareMap);
        vision = new Vision(hardwareMap, getAlliance(), true);
        follower.setPose(startingPose());
    }

    @Override
    public void run() {
        if (localizationReady()) follower.update();
        super.run();
        showTelemetry();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        reset();
        CommandScheduler scheduler = CommandScheduler.getInstance();
        try {
            if (Constants.foresightConfig == null) {
                telemetry.addLine("Run AutoTune > Foresight Tuner and export its config before running.");
                telemetry.update();
                waitForStart();
                return;
            }

            initialize();
            while (opModeInInit() && !isStopRequested()) {
                localizer.refresh();
                run();
                idle();
            }
            waitForStart();
            if (isStopRequested()) return;
            localizer.refresh();
            if (localizer.usingCachedSample()) localizer.refresh();
            if (!localizer.isFresh()) {
                reportPinpointStop();
                return;
            }

            follower.setPose(startingPose());
            Command routine = autoRoutine();
            schedule(routine);
            while (opModeIsActive() && routine.isScheduled()) {
                localizer.refresh();
                if (!localizationReady()) {
                    stopDrive();
                    reportPinpointStop();
                    break;
                }
                run();
                idle();
            }
        } finally {
            scheduler.cancelAll();
            if (transit != null) transit.cancelFeeding();
            if (intake != null) {
                intake.stop();
                intake.raiseFlower();
            }
            if (shooter != null) shooter.stop();
            if (vision != null) vision.stop();
            if (follower != null) stopDrive();
            reset();
        }
    }

    private static Pose2D toCellFieldPose(Pose pose) {
        return new Pose2D(DistanceUnit.INCH,
                VISUALIZER_FIELD_CENTER_INCHES - pose.y(),
                pose.x() - VISUALIZER_FIELD_CENTER_INCHES,
                AngleUnit.RADIANS, pose.heading() + Math.PI / 2.0);
    }

    private boolean localizationReady() {
        return localizer.isFresh() || localizer.usingCachedSample();
    }

    private String pinpointStatus() {
        DeviceStatus status = pinpoint.getDeviceStatus();
        if (localizer.usingCachedSample()) return status + " (using last good sample)";
        if (status == DeviceStatus.READY && !localizer.isFresh()) return "READY (invalid pose or velocity)";
        return status.toString();
    }

    private void reportPinpointStop() {
        String status = pinpointStatus();
        RobotLog.ww(getClass().getSimpleName(), "Stopped on %s: Pinpoint %s", activePath, status);
        telemetry.addData("Autonomous stopped", "Pinpoint %s on %s", status, activePath);
        telemetry.update();
    }

    static final class CachedPinpointLocalizer implements Localizer {
        private final Localizer sensor;
        private final GoBildaPinpointDriver pinpoint;
        private MotionState state = MotionState.zero();
        private long lastGoodSampleNanos;
        private boolean fresh;
        private boolean usingCachedSample;

        CachedPinpointLocalizer(Localizer sensor, GoBildaPinpointDriver pinpoint) {
            this.sensor = sensor;
            this.pinpoint = pinpoint;
        }

        void refresh() {
            sensor.update();
            acceptSample(pinpoint.getDeviceStatus(), sensor.state(), System.nanoTime());
        }

        void acceptSample(DeviceStatus status, MotionState sample, long nowNanos) {
            usingCachedSample = status == DeviceStatus.FAULT_BAD_READ && fresh
                    && nowNanos - lastGoodSampleNanos <= PINPOINT_BAD_READ_HOLD_NANOS;
            fresh = status == DeviceStatus.READY && isFinite(sample);
            if (fresh) {
                state = sample;
                lastGoodSampleNanos = nowNanos;
            }
        }

        boolean isFresh() {
            return fresh;
        }

        boolean usingCachedSample() {
            return usingCachedSample;
        }

        private static boolean isFinite(MotionState sample) {
            if (sample == null) return false;
            Pose pose = sample.pose();
            Velocity velocity = sample.velocity();
            return pose != null && velocity != null
                    && Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading())
                    && Double.isFinite(velocity.vx) && Double.isFinite(velocity.vy) && Double.isFinite(velocity.omega);
        }

        @Override
        public MotionState state() {
            return state;
        }

        @Override
        public void setPose(Pose pose) {
            sensor.setPose(pose);
            state = state.withPose(pose);
        }

        @Override
        public void update() {
        }

        @Override
        public void reset() {
            fresh = false;
            usingCachedSample = false;
            state = MotionState.zero();
            sensor.reset();
        }
    }

    void deployFlower() {
        if (intake.getFlowerState() == Intake.FlowerState.RAISED) intake.toggleFlower();
    }

    private void stopDrive() {
        follower.stop();
        follower.drivetrain.stop();
    }

    Command approachShot(Command path, Pose endpoint, AutoHiveTarget target) {
        return path.beforeStarting(() -> shooter.setDistanceTarget(target.distanceCmAt(endpoint)));
    }

    Command followPath(String name, Path path) {
        return followPath(name, path, 0);
    }

    private Command followPath(String name, Path path, long waitMs) {
        return new CommandBase() {
            private ElapsedTime arrivalWait;

            @Override
            public void initialize() {
                arrivalWait = null;
                activePath = name;
                follower.follow(path);
            }

            @Override
            public void execute() {
                if (waitMs > 0 && arrivalWait == null && !follower.isBusy()) {
                    arrivalWait = new ElapsedTime();
                }
            }

            @Override
            public boolean isFinished() {
                return !follower.isBusy()
                        && (waitMs == 0 || (arrivalWait != null && arrivalWait.milliseconds() >= waitMs));
            }

            @Override
            public void end(boolean interrupted) {
                if (interrupted) stopDrive();
            }
        };
    }

    Command collectDuring(Command deadline) {
        return new ParallelDeadlineGroup(deadline, new FunctionalCommand(
                this::requestCollection,
                this::requestCollection,
                interrupted -> {
                    intake.updateShotFeed(false);
                    transit.cancelFeeding();
                },
                () -> false, intake, transit));
    }

    private void requestCollection() {
        intake.updateInputs(true, false);
        transit.updateIntakeRequest(true, false);
    }

    Command shoot(AutoHiveTarget target) {
        return shoot(target, null);
    }

    Command shoot(AutoHiveTarget target, Runnable onFeedStarted) {
        return new AutoShootCommand(follower, shooter, intake, transit, target,
                this::localizationReady, SHOT_DURATION_MS, SHOT_TIMEOUT_MS) {
            private boolean feedActionRan;

            @Override
            public void initialize() {
                super.initialize();
                feedActionRan = false;
            }

            @Override
            public void execute() {
                super.execute();
                if (onFeedStarted != null && !feedActionRan
                        && transit.getFiringState() == Transit.FiringState.FEEDING) {
                    onFeedStarted.run();
                    feedActionRan = true;
                }
                telemetry.addData("Shot", getStatus());
                telemetry.addData("Shot CELL", target.getCluster());
                telemetry.addData("Shot distance (cm)", "%.1f", target.getDistanceCm());
                telemetry.addData("Shot target (ticks/s)", "%.0f", shooter.getTargetVelocity());
                telemetry.addData("Shot pitch", "%.3f", shooter.getPitchPosition());
            }

            @Override
            public void end(boolean interrupted) {
                double distance = target.getDistanceCm();
                double velocity = shooter.getTargetVelocity();
                double pitch = shooter.getPitchPosition();
                super.end(interrupted);
                RobotLog.ii(Blue3Tip.this.getClass().getSimpleName(), "%s %s | %.1f cm, %.0f ticks/s, pitch %.3f | %s",
                        activePath, target.getCluster(), distance, velocity, pitch, getStatus());
            }
        };
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Path", activePath);
        telemetry.addData("Pinpoint", pinpointStatus());
        telemetry.addData("Pose (in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Flower", intake.getFlowerState());
        telemetry.update();
    }

    public Path startToShoot1() {
        return line(start, startToShoot1).linear(start, startToShoot1);
    }

    private Path shoot1ToGarden() {
        return curve(shoot1ToGardenStart, shoot1ToGardenControl1, shoot1ToGarden)
                .linear(shoot1ToGardenStart, shoot1ToGarden);
    }

    private Path gardenToShoot2() {
        return curve(gardenToShoot2Start, gardenToShoot2Control1, gardenToShoot2Control2, gardenToShoot2)
                .linear(gardenToShoot2Start, gardenToShoot2);
    }

    public Path shoot2ToPreload() {
        return curve(shoot2ToPreloadStart, shoot2ToPreloadControl1, shoot2ToPreload)
                .linear(shoot2ToPreloadStart, shoot2ToPreload);
    }

    public Path preloadToShoot3() {
        return line(preloadToShoot3Start, preloadToShoot3)
                .linear(preloadToShoot3Start, preloadToShoot3);
    }

    private Path shoot3ToFlower1() {
        return curve(preloadToShoot3, shoot3ToFlower1Control1, shoot3ToFlower1Control2, shoot3ToFlower1)
                .heading(Interpolator.piecewise()
                        .until(0.201,
                                Interpolator.linear(shoot3ToFlower1Segment1Start, shoot3ToFlower1Segment1End))
                        .until(1, Interpolator.constant(shoot3ToFlower1Segment2Heading)));
    }

    private Path flower1ToShoot4() {
        return curve(shoot3ToFlower1, flower1ToShoot4Control1, flower1ToShoot4)
                .heading(Interpolator.piecewise()
                        .until(0.8232, Interpolator.constant(flower1ToShoot4Segment1Heading))
                        .until(1, Interpolator.linear(flower1ToShoot4Segment2Start, flower1ToShoot4Segment2End)));
    }

    public Path shoot4ToFlower2() {
        return curve(flower1ToShoot4, shoot4ToFlower2Control1, shoot4ToFlower2)
                .heading(Interpolator.piecewise()
                        .until(0.1855,
                                Interpolator.linear(shoot4ToFlower2Segment1Start, shoot4ToFlower2Segment1End))
                        .until(1, Interpolator.constant(shoot4ToFlower2Segment2Heading)));
    }

    public Path flower2ToShoot5() {
        return curve(flower2ToShoot5Start, flower2ToShoot5Control1, flower2ToShoot5)
                .linear(flower2ToShoot5Start, flower2ToShoot5);
    }

    public Path shoot5ToPark() {
        return curve(flower2ToShoot5, shoot5ToParkControl1, shoot5ToPark)
                .heading(Interpolator.piecewise()
                        .until(0.225,
                                Interpolator.linear(shoot5ToParkSegment1Start, shoot5ToParkSegment1End))
                        .until(1, Interpolator.constant(shoot5ToParkSegment2Heading)));
    }
}
