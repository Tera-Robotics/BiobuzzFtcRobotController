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

@NextAutonomous(name = "Flower Red Master", group = "Auto")
public class FlowerRedMaster extends NextOpMode {
    private static final double GARDEN_COLLECT_WAIT_MS = 1500.0;
    private static final double FLOWER_WIGGLE_BACK_INCHES = 0.09;
    private static final double FLOWER_WIGGLE_FRONT_INCHES = 0.09;
    private static final double FLOWER_WIGGLE_MAX_SPEED = 0.45;
    private static final double FLOWER_WIGGLE_STEP_TIMEOUT_MS = 700.0;
    private static final double FLOWER_COLLECT_SETTLE_MS = 1000.0;
    private static final int[] HIVE2_TIP_CHECK_TAG_IDS = {30, 33};

    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose start = poseFactory.of(56, 8, 270);
    private final Pose shootPositionLeftHive = poseFactory.of(56, 14, 270);
    private final Pose leftGarden = poseFactory.of(22.745, 5.56, 180);
    private final Pose collectGardenPollens = poseFactory.of(11.5, 5.56, 180);
    private final Pose shootPositionLeftHive2 = poseFactory.of(47.14, 112.42, 111);
    private final Pose shootPositionLeftHive2Control1 = poseFactory.of(33.06, 57.58, 0);
    private final Pose shootPositionLeftHive2Control2 = poseFactory.of(29.25, 109.36, 0);
    private final Pose leftUpperFlower = poseFactory.of(50.44, 122.8, 90);
    private final Pose leftUpperFlowerBack = offsetAlongHeading(leftUpperFlower, -FLOWER_WIGGLE_BACK_INCHES);
    private final Pose leftUpperFlowerFront = offsetAlongHeading(leftUpperFlower, FLOWER_WIGGLE_FRONT_INCHES);
    private final Pose hive2ToHive1Control1 = poseFactory.of(28.51, 81.51, 0);
    private final Pose tipShootPosition = poseFactory.of(30.63, 21.85, -137);
    private final Pose leftPark = poseFactory.of(8.5, 90, 0);

    private final Robot robot;
    private final Follower follower;

    public FlowerRedMaster(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, createCleanupHook(robot));
        this.robot = robot;

        MainTeleop.LAB_TAG_GROUP = MainTeleop.LabTagGroup.AUTO_FROM_LAST_OPMODE;
        Limelight.USE_BLUE_TAGS = false;
        Limelight.RED_PIPELINE_APRILTAG = 0;
        Limelight.RED_GROUP_1_TAG_IDS = "30,33";
        Limelight.RED_GROUP_2_TAG_IDS = "34,37";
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

    private static Pose offsetAlongHeading(Pose base, double inchesForward) {
        double headingRad = base.heading();
        return poseFactory.of(
                base.x() + inchesForward * Math.cos(headingRad),
                base.y() + inchesForward * Math.sin(headingRad),
                Math.toDegrees(headingRad)
        );
    }

    public Path hive1() {
        return linearPath(start, shootPositionLeftHive);
    }

    public Path toGarden() {
        return linearPath(shootPositionLeftHive, leftGarden)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path collectGardenBalls() {
        return linearPath(leftGarden, collectGardenPollens)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.25));
    }

    public Path gardenToHive2() {
        return Paths.curve(
                        collectGardenPollens,
                        shootPositionLeftHive2Control1,
                        shootPositionLeftHive2Control2,
                        shootPositionLeftHive2
                )
                .linear(collectGardenPollens, shootPositionLeftHive2);
    }

    public Path hive2ToFlower() {
        return linearPath(shootPositionLeftHive2, leftUpperFlower)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.8));
    }

    public Path flowerToHive2() {
        return linearPath(leftUpperFlower, shootPositionLeftHive2);
    }

    public Path hiveToPark() {
        return linearPath(shootPositionLeftHive2, leftPark);
    }

    public Path hive2ToHive1() {
        return Paths.curve(shootPositionLeftHive2, hive2ToHive1Control1, tipShootPosition)
                .linear(shootPositionLeftHive2, tipShootPosition);
    }

    public Path hive1ToPark() {
        return linearPath(tipShootPosition, leftPark);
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
                                flowerWiggleMove(leftUpperFlower, leftUpperFlowerBack),
                                flowerWiggleMove(leftUpperFlowerBack, leftUpperFlowerFront),
                                flowerWiggleMove(leftUpperFlowerFront, leftUpperFlowerBack),
                                flowerWiggleMove(leftUpperFlowerBack, leftUpperFlower),
                                hold(follower, leftUpperFlower),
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
                hold(follower, shootPositionLeftHive),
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
                hold(follower, shootPositionLeftHive2),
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
                                finishShotAndPark(shootPositionLeftHive2, hiveToPark())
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
