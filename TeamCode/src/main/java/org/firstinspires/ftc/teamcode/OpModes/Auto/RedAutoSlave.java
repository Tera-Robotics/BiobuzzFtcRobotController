
package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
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
@NextAutonomous(name = "Red Auto Slave", group = "Auto", preselectTeleop = "TeleOp Principal")
public class RedAutoSlave extends NextOpMode {
    private static final double WAIT_FOR_TAG_TIMEOUT_MS = 15000.0;
    private static final int HIVE1_MIN_FRESH_FRAMES = 3;
    private static final int[] HIVE1_REQUIRED_TAG_IDS = {30, 33};

    private final Robot robot;
    private final Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private boolean hive1TagDetected = false;
    private boolean hive2FallbackTriggered = false;

    private final Pose start = poseFactory.of(58, 133.1, 90);

    private final Pose leftHive1 = poseFactory.of(58, 116, 90);

    private final Pose cpLeftHive2 = poseFactory.of(69.21, 97.55, -90);

    private final Pose leftHive2 = poseFactory.of(58, 14, -90);

    private final Pose cpPark = poseFactory.of(95.11, 124.16, 0);

    private final Pose park = poseFactory.of(9.14, 122, 0);

    public RedAutoSlave(Robot robot) {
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

    public Path startToHive1() {
        return linearPath(start, leftHive1);
    }

    public Path hive1ToPark() {
        return linearPath(leftHive1, park);
    }

    public Path hive1ToHive2() {
        return Paths.curve(leftHive1, cpLeftHive2, leftHive2)
                .linear(leftHive1, leftHive2);
    }

    public Path hive2ToPark() {
        return Paths.curve(leftHive2, cpPark, park)
                .linear(leftHive2, park);
    }

    @Override
    public void start() {
        hive1TagDetected = false;
        hive2FallbackTriggered = false;

        sequential(
                robot.launcherServo.closeShooter(),
                robot.collector.stopCollector(),
                robot.launcher.stopCommand(),
                follow(follower, startToHive1()),
                hold(follower, leftHive1),
                waitMs(150),
                instant(robot.limelight::resetForFreshReading),
                race(
                        sequential(
                                waitUntil(() -> robot.limelight.isCurrentlySeeingAnyTag(HIVE1_REQUIRED_TAG_IDS)
                                        && robot.limelight.hasFreshTargetFrames(HIVE1_MIN_FRESH_FRAMES)),
                                instant(() -> hive1TagDetected = true)
                        ),
                        waitMs(WAIT_FOR_TAG_TIMEOUT_MS)
                ),
                conditional(
                        () -> hive1TagDetected,
                        sequential(
                                robot.shootAfterVisionAuto(),
                                follow(follower, hive1ToPark())
                        ),
                        sequential(
                                instant(() -> hive2FallbackTriggered = true),
                                deadline(
                                        follow(follower, hive1ToHive2()),
                                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                                ),
                                hold(follower, leftHive2),
                                waitMs(200),
                                robot.shootAuto(),
                                follow(follower, hive2ToPark())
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
        Telemetry.log("/Auto/Hive1TagDetected", hive1TagDetected);
        Telemetry.log("/Auto/Hive2Fallback", hive2FallbackTriggered);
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

