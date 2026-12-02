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
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.OpModes.teleop.MainTeleop;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.LauncherServo;
import org.firstinspires.ftc.teamcode.mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;

@NextAutonomous(name = "Blue Auto Slave", group = "Auto")
public class BlueAutoSlave extends NextOpMode {
    private static final double WAIT_FOR_TAG_TIMEOUT_MS = 12000.0;
    private static final int HIVE1_MIN_FRESH_FRAMES = 3;
    //private static final int[] HIVE1_REQUIRED_TAG_IDS = {38, 41};
    private static final int[] HIVE1_REQUIRED_TAG_IDS = {38, 41};
    private static final double HIVE2_HOLD_START_HEADING_UNTIL_COMPLETION = 0.8;
    private static final double HIVE2_RED_MID_TURN_DEGREES = 180.0;

    private static final PoseFactory poseFactory = PoseFactory.degrees().mirrorAroundPoint(72, 72);

    private static final Pose start = poseFactory.of(60.1645, 131.8007, 90);
    private final Pose rightHive1 = poseFactory.of(60.3538, 114.3441, 90);
    private final Pose cpRightHive2 = poseFactory.of(58.9981, 50.6189, 0);
    private final Pose rightHive2 = poseFactory.of(58.635, 22.4791, -90);
    private final Pose cpPark = poseFactory.of(8.9457, 51.4338, 0);
    private final Pose parkPosition = poseFactory.of(34.5468, 115.8975, 0);
    private final Pose parking = poseFactory.of(11.0266, 116.56, 0);

    private final Robot robot;
    private final Follower follower;
    private boolean hive1TagDetected = false;

    public BlueAutoSlave(Robot robot) {
        super(robot, BulkReadHook.INSTANCE, createCleanupHook(robot));
        this.robot = robot;

        MainTeleop.LAB_TAG_GROUP = MainTeleop.LabTagGroup.AUTO_FROM_LAST_OPMODE;
        Limelight.USE_BLUE_TAGS = true;
        Limelight.BLUE_PIPELINE_APRILTAG = 3;
        Limelight.BLUE_GROUP_1_TAG_IDS = "38,41";
        Limelight.BLUE_GROUP_2_TAG_IDS = "42,45";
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

    // Sai da posição inicial em linha reta até a posição de leitura/tiro da Hive 1 (-90° espelhado)
    public Path driveStraightFromStartToHive1() {
        return linearPath(start, rightHive1);
    }

    // Vai direto da Hive 1 até a vaga final de estacionamento (quando detecta a tag na Hive 1)
    public Path parkDirectlyFromHive1() {
        return linearPath(rightHive1, parking);
    }

    // Faz a curva da Hive 1 até a Hive 2 mantendo -90° em 75% do trajeto e girando via 0° para 90° só no final
    public Path curveHive1ToHive2HoldMinus90ThenTurnTo90() {
        double midHeadingRad = poseFactory.of(0, 0, HIVE2_RED_MID_TURN_DEGREES).heading();
        double endHeadingRad = rightHive2.heading();
        return Paths.curve(rightHive1, cpRightHive2, rightHive2)
                .heading(Interpolator.piecewise()
                        .until(HIVE2_HOLD_START_HEADING_UNTIL_COMPLETION, Interpolator.constant(rightHive1))
                        .until((1.0 + HIVE2_HOLD_START_HEADING_UNTIL_COMPLETION) / 2.0,
                                Interpolator.linear(rightHive1.heading(), midHeadingRad))
                        .until(1.0, Interpolator.linear(midHeadingRad, endHeadingRad)));
    }

    // Contorna pela curva até ficar alinhado em frente à vaga de estacionamento (parkPosition)
    public Path curveFromHive2ToParkAlignment() {
        return Paths.curve(rightHive2, cpPark, parkPosition)
                .linear(rightHive2, parkPosition);
    }

    // Entra em linha reta do ponto de alinhamento até parar dentro do estacionamento (parking)
    public Path driveStraightIntoParking() {
        return linearPath(parkPosition, parking);
    }

    @Override
    public void start() {
        hive1TagDetected = false;

        sequential(
                robot.launcherServo.closeShooter(),
                robot.collector.stopCollector(),
                robot.launcher.stopCommand(),
                follow(follower, driveStraightFromStartToHive1()),
                hold(follower, rightHive1),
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
                                follow(follower, parkDirectlyFromHive1())
                        ),
                        sequential(
                                deadline(
                                        follow(follower, curveHive1ToHive2HoldMinus90ThenTurnTo90()),
                                        robot.launcher.followRpmCommand(robot.limelight::getTargetRpm)
                                ),
                                hold(follower, rightHive2),
                                waitMs(200),
                                robot.shootAuto(),
                                follow(follower, curveFromHive2ToParkAlignment()),
                                follow(follower, driveStraightIntoParking())
                        )
                )
        ).schedule();
    }

    @Override
    public void periodic() {
        follower.update();
    }
}
