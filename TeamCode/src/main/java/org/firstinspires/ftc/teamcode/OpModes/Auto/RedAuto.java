
package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.LauncherServo;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;
import dev.nextftc.telemetry.Telemetry;

@NextAutonomous(name = "Red Auto", group = "Auto", preselectTeleop = "TeleOp Principal")
public class RedAuto extends NextOpMode {
    private static final double GARDEN_COLLECT_WAIT_MS = 1500.0;
    private static final int[] HIVE2_TIP_CHECK_TAG_IDS = {30, 33};

    private final Robot robot;
    private final Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private boolean tipFallbackTriggered = false;

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose shootPositionLeftHive = poseFactory.of(56, 14, 270);
    private final Pose leftGarden = poseFactory.of(22.745, 5.56, 180);
    private final Pose collectGardenPollens = poseFactory.of(12.5, 5.56, 180);
    private final Pose shootPositionLeftHive2 = poseFactory.of(38.5, 119.65,121);
    private final Pose hive2ToHive1Control1 = poseFactory.of(28.51, 81.51, 0);
    private final Pose tipShootPosition = poseFactory.of(30.63, 21.85, -137);
    private final Pose leftPark = poseFactory.of(8.5, 90, 0);

    public RedAuto(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, createCleanupHook(robot));
        this.robot = robot;

        robot.launcherServo.shootServo.setPosition(LauncherServo.CLOSE_POSITION);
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

    public Path hive1() {
        return linearPath(start, shootPositionLeftHive);
    }

    public Path toGarden() {
        return linearPath(shootPositionLeftHive, leftGarden)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.6));

    }
    public Path collectGardenBalls() {
        return linearPath(leftGarden, collectGardenPollens)
        .with(Constants.foresightConfig.maxPathSpeed.at(0.26));
    }
    public Path gardenToHive2() {
        return linearPath(collectGardenPollens, shootPositionLeftHive2);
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
    @Override
    public void start() {
        tipFallbackTriggered = false;
        sequential(
                robot.launcherServo.closeShooter(),
                deadline(
                        follow(follower, hive1()),
                        robot.lowCollectAuto(),
                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                ),
                hold(follower, shootPositionLeftHive),
                robot.collector.stopCollector(),
                waitMs(200),
                robot.shootAuto(),

                // Mantém o coletor ligado durante o trajeto e por mais alguns segundos parado em leftGarden
                deadline(
                        sequential(
                                follow(follower, toGarden()),
                                follow(follower,collectGardenBalls()),
                                hold(follower, collectGardenPollens),
                                waitMs(GARDEN_COLLECT_WAIT_MS)
                        ),
                        robot.collectAuto()
                ),

                deadline(
                        follow(follower, gardenToHive2()),
                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                ),
                hold(follower, shootPositionLeftHive2),
                robot.collector.stopCollector(),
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
                                follow(follower, hiveToPark())
                        ),
                        sequential(
                                instant(() -> tipFallbackTriggered = true),
                                deadline(
                                        follow(follower, hive2ToHive1()),
                                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                                ),
                                hold(follower, tipShootPosition),
                                robot.collector.stopCollector(),
                                waitMs(200),
                                robot.shootAuto(),
                                follow(follower, hive1ToPark())
                        )
                )

        ).schedule();
    }

    @Override
    public void periodic() {
        follower.update();

        Pose pose = follower.pose();
        Telemetry.log("/Auto/PoseX", pose.x());
        Telemetry.log("/Auto/PoseY", pose.y());
        Telemetry.log("/Auto/HeadingDeg", Math.toDegrees(pose.heading()));
        Telemetry.log("/Auto/TipFallback", tipFallbackTriggered);
        Telemetry.log("/Launcher/State", robot.launcher.getState().name());
        Telemetry.log("/Launcher/TargetRPM", robot.launcher.getTargetRPM());
        Telemetry.log("/Launcher/CurrentRPM", robot.launcher.getCurrentRPM());
        Telemetry.log("/Launcher/Ready", robot.launcher.isReady());
        Telemetry.log("/Vision/HasTarget", robot.limelight.hasLiveTarget());
        Telemetry.log("/Vision/UsingMemory", robot.limelight.isUsingMemoryFallback());
        Telemetry.log("/Vision/LiveFrames", robot.limelight.getLiveFramesCount());
        Telemetry.log("/Vision/TagId", robot.limelight.getLastTagId());
        double dist = robot.limelight.getDistanceMeters();
        Telemetry.log("/Vision/DistanceM", Double.isNaN(dist) ? -1.0 : dist);
        Telemetry.log("/Vision/TableRPM", robot.limelight.getTargetRpm());
    }
}

