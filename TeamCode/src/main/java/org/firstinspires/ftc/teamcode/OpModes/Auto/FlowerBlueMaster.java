package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.OpModes.teleop.MainTeleop;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.FlowerServos;
import org.firstinspires.ftc.teamcode.mechanisms.LauncherServo;
import org.firstinspires.ftc.teamcode.mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;

@NextAutonomous(name = "Flower Blue Master", group = "Auto")
public class FlowerBlueMaster extends NextOpMode {
    private static final double GARDEN_COLLECT_WAIT_MS = 1500.0;
    private static final double FLOWER_WIGGLE_BACK_INCHES = 0.09;
    private static final double FLOWER_WIGGLE_FRONT_INCHES = 0.09;
    private static final double FLOWER_WIGGLE_MAX_SPEED = 0.45;
    private static final double FLOWER_WIGGLE_STEP_TIMEOUT_MS = 700.0;
    private static final double FLOWER_COLLECT_SETTLE_MS = 1000.0;
    private static final int[] HIVE2_TIP_CHECK_TAG_IDS = {38, 41};

    private static final PoseFactory poseFactory = PoseFactory.degrees().mirrorAroundPoint(72, 72);
    private static final Pose start = poseFactory.of(56, 8, 270);
    private final Pose shootPositionRightHive = poseFactory.of(56, 14, 270);
    private final Pose rightGarden = poseFactory.of(22.745, 5.8, 180);
    private final Pose collectGardenPollens = poseFactory.of(11.5, 5.8, 180);
    private final Pose shootPositionRightHive2 = poseFactory.of(47.14, 112.42, 111);
    private final Pose shootPositionRightHive2Control1 = poseFactory.of(33.06, 57.58, 0);
    private final Pose shootPositionRightHive2Control2 = poseFactory.of(29.25, 109.36, 0);
    private final Pose rightUpperFlower = poseFactory.of(50.44, 122.9, 90);
    private final Pose rightUpperFlowerBack = offsetAlongHeading(rightUpperFlower, -FLOWER_WIGGLE_BACK_INCHES);
    private final Pose rightUpperFlowerFront = offsetAlongHeading(rightUpperFlower, FLOWER_WIGGLE_FRONT_INCHES);
    private final Pose hive2ToHive1Control1 = poseFactory.of(28.51, 81.51, 0);
    private final Pose tipShootPosition = poseFactory.of(30.63, 21.85, -137);
    private final Pose rightPark = poseFactory.of(8.5, 90, 0);

    private final Robot robot;
    private final Follower follower;

    public FlowerBlueMaster(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, createCleanupHook(robot));
        this.robot = robot;

        MainTeleop.LAB_TAG_GROUP = MainTeleop.LabTagGroup.AUTO_FROM_LAST_OPMODE;
        Limelight.USE_BLUE_TAGS = true;
        Limelight.BLUE_PIPELINE_APRILTAG = 3;
        Limelight.BLUE_GROUP_1_TAG_IDS = "38,41";
        Limelight.BLUE_GROUP_2_TAG_IDS = "42,45";
        robot.launcherServo.shootServo.setPosition(LauncherServo.CLOSE_POSITION);
        robot.flowerServos.resetToNormalNow();
        //robot.flowerServos.rampServo2.setPosition(FlowerServos.NORMAL_POSITION);
        robot.limelight.initVision(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
    }

    private static OpModeHook createCleanupHook(Robot robot) {
        return new OpModeHook() {
            @Override
            public void beforeStart() {
                robot.bindMechanismMotorsOnly();
            }

            @Override
            public void afterEnd() {
                robot.flowerServos.stopCrServoIfRunning();
                robot.collector.stopMotorsNow();
                robot.launcher.stop();
                robot.limelight.stopVision();
                robot.restoreAllMotors();
            }
        };
    }

    private static Path linearPath(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    // base já vem espelhado por poseFactory; aplicar offset direto evita espelhar duas vezes
    private static Pose offsetAlongHeading(Pose base, double inchesForward) {
        double headingRad = base.heading();
        return new Pose(
                base.x() + inchesForward * Math.cos(headingRad),
                base.y() + inchesForward * Math.sin(headingRad),
                headingRad
        );
    }

    public Path hive1() {
        return linearPath(start, shootPositionRightHive);
    }

    public Path toGarden() {
        return linearPath(shootPositionRightHive, rightGarden)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path collectGardenBalls() {
        return linearPath(rightGarden, collectGardenPollens)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.28));
    }

    public Path gardenToHive2() {
        return Paths.curve(
                        collectGardenPollens,
                        shootPositionRightHive2Control1,
                        shootPositionRightHive2Control2,
                        shootPositionRightHive2
                )
                .linear(collectGardenPollens, shootPositionRightHive2);
    }

    public Path hive2ToFlower() {
        return linearPath(shootPositionRightHive2, rightUpperFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.8));
    }

    public Path flowerToHive2() {
        return linearPath(rightUpperFlower, shootPositionRightHive2);
    }

    public Path hiveToPark() {
        return linearPath(shootPositionRightHive2, rightPark);
    }

    public Path hive2ToHive1() {
        return Paths.curve(shootPositionRightHive2, hive2ToHive1Control1, tipShootPosition)
                .linear(shootPositionRightHive2, tipShootPosition);
    }

    public Path hive1ToPark() {
        return linearPath(tipShootPosition, rightPark);
    }

    private Command flowerWiggleMove(Pose from, Pose to) {
        return race(
                follow(follower, linearPath(from, to)
                        .with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_WIGGLE_MAX_SPEED))),
                waitMs(FLOWER_WIGGLE_STEP_TIMEOUT_MS)
        );
    }

    private Command collectFlowerWithWiggle() {
        return sequential(
                deadline(
                        sequential(
                                follow(follower, hive2ToFlower()),
                                flowerWiggleMove(rightUpperFlower, rightUpperFlowerBack),
                                flowerWiggleMove(rightUpperFlowerBack, rightUpperFlowerFront),
                                flowerWiggleMove(rightUpperFlowerFront, rightUpperFlowerBack),
                                flowerWiggleMove(rightUpperFlowerBack, rightUpperFlower),
                                hold(follower, rightUpperFlower),
                                waitMs(FLOWER_COLLECT_SETTLE_MS)
                        ),
                        robot.collectAuto()
                ),
                robot.collector.stopCollector()
        );
    }

    private Command finishShotAndPark(Pose shootPose, Path parkPath) {
        return sequential(
                hold(follower, shootPose),
                waitMs(200),
                robot.shootAuto(),
                parallel(
                        follow(follower, parkPath),
                        waitMs(2000),
                        robot.flowerServos.backToNormalPos()
                )
        );
    }

    @Override
    public void start() {
        sequential(
                robot.launcherServo.closeShooter(),
                robot.flowerServos.backToNormalPos(),
                robot.collector.stopCollector(),
                deadline(
                        follow(follower, hive1()),
                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                ),
                hold(follower, shootPositionRightHive),
                waitMs(200),
                robot.shootAuto(),

                // Mantém o coletor ligado durante o trajeto e por mais alguns segundos parado em collectGardenPollens
                deadline(
                        sequential(
                                follow(follower, toGarden()),
                                follow(follower, collectGardenBalls()),
                                hold(follower, collectGardenPollens),
                                waitMs(GARDEN_COLLECT_WAIT_MS)
                        ),
                        robot.collectAuto()
                ),
                robot.collector.stopCollector(),

                deadline(
                        follow(follower, gardenToHive2()),
                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                ),
                hold(follower, shootPositionRightHive2),
                deadline(
                        race(
                                waitMs(100),
                                robot.collector.expellCollect(0.0, -0.7)
                                        .setEnd(interrupted -> robot.collector.stopMotorsNow())
                        ),
                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                ),
                robot.collector.stopCollector(),
                deadline(
                        robot.waitForFreshVisionCommand(),
                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                ),
                conditional(
                        () -> robot.limelight.hasSeenAnyTagSinceReset(HIVE2_TIP_CHECK_TAG_IDS),
                        sequential(
                                robot.shootAfterVisionAuto(),
                                robot.flowerServos.deployRamp(),
                                collectFlowerWithWiggle(),
                                deadline(
                                        parallel(
                                                follow(follower, flowerToHive2()),
                                                robot.flowerServos.backToNormalPos()
                                        ),
                                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                                ),
                                finishShotAndPark(shootPositionRightHive2, hiveToPark())
                        ),
                        sequential(
                                deadline(
                                        parallel(
                                                follow(follower, hive2ToHive1()),
                                                robot.flowerServos.backToNormalPos()
                                        ),
                                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                                ),
                                finishShotAndPark(tipShootPosition, hive1ToPark())
                        )
                )
        ).schedule();
    }

    @Override
    public void periodic() {
        follower.update();
    }
}
