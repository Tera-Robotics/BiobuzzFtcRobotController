package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.match;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import androidx.annotation.NonNull;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.groups.Groups;

import org.firstinspires.ftc.teamcode.OpModes.teleop.RobotState;
import org.firstinspires.ftc.teamcode.mechanisms.Collector;
import org.firstinspires.ftc.teamcode.mechanisms.ContinuousServo;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Launcher;
import org.firstinspires.ftc.teamcode.mechanisms.LauncherServo;
import org.firstinspires.ftc.teamcode.mechanisms.Limelight;

import java.util.EnumMap;
import java.util.Set;
import java.util.function.BooleanSupplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.util.EventLoop;

public class Robot implements NextRobot {

    public final Drivetrain drivetrain = new Drivetrain();

    public final Collector collector = new Collector();
    public final LauncherServo launcherServo = new LauncherServo();
    public final Launcher launcher = new Launcher();
    public final ContinuousServo continuousServo = new ContinuousServo();
    public final Limelight limelight = new Limelight();

    public RobotState currentState = RobotState.COLLECT;

    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return Set.of(launcherServo, launcher, collector, drivetrain, limelight);
    }

    public Command handleState(BooleanSupplier buttonX, BooleanSupplier dpadDown) {
        EnumMap<RobotState, Command> cases = new EnumMap<>(RobotState.class);
        cases.put(RobotState.COLLECT, lazy(() -> collectState(buttonX, dpadDown)));
        cases.put(RobotState.PREPARE, lazy(() -> prepareState(buttonX, dpadDown)));
        cases.put(RobotState.SHOOT, lazy(() -> shootState(dpadDown)));

        // Declara os 3 mecanismos explicitamente porque lazy() não expõe requirements antes do start()
        return Groups.loop(match(() -> currentState, cases))
                .requiring(collector, launcher, launcherServo);
    }

    public RobotState getCurrentState() {
        return currentState;
    }

    /**
     * Composição declarativa em Ivy: executa o comando normal do coletor; enquanto dpadDown
     * estiver segurado, pausa o fluxo normal para cuspir e retoma o estado anterior ao soltar.
     */
    private Command withAntiJam(Command normalCommand, BooleanSupplier dpadDown) {
        return Groups.loop(
                conditional(
                        dpadDown,
                        collector.expellCollect(-1, -0.6)
                                .setEnd(interrupted -> collector.stopMotorsNow())
                                .until(() -> !dpadDown.getAsBoolean()),
                        normalCommand.until(dpadDown)
                )
        );
    }

    // 1. ESTADO DE COLETA:
    public Command collectState(BooleanSupplier buttonX, BooleanSupplier dpadDown) {
        return sequential(
                launcherServo.closeShooter(),               // Fecha o servo
                launcher.stopCommand(),                     // Desliga o lançador para poupar bateria e dar força total ao coletor
                withAntiJam(collector.smartCollect(1, 0.8), dpadDown)
                        .until(() -> buttonX.getAsBoolean() && !dpadDown.getAsBoolean()),
                instant(collector::stopMotorsNow),
                instant(() -> currentState = RobotState.PREPARE)
        );
    }

    // 2. ESTADO DE PREPARO: atualiza o RPM ao vivo pela Limelight até o segundo toque no X
    public Command prepareState(BooleanSupplier buttonX, BooleanSupplier dpadDown) {
        return sequential(
                deadline(
                        sequential(
                                withAntiJam(collector.holdStopped(), dpadDown).until(() -> !buttonX.getAsBoolean()),
                                withAntiJam(collector.holdStopped(), dpadDown).until(() -> buttonX.getAsBoolean() && !dpadDown.getAsBoolean())
                        ),
                        launcher.followRpmCommand(limelight::getTargetRpm)
                ),
                instant(() -> currentState = RobotState.SHOOT)
        );
    }

    // 3. ESTADO DE DISPARO:
    public Command shootState(BooleanSupplier dpadDown) {
        return sequential(
                launcherServo.openShooter(),                // Abre o servo
                race(
                        waitMs(200),
                        withAntiJam(collector.holdStopped(), dpadDown)
                ),
                race(
                        waitMs(1200),                       // Atira por 1.2 segundos
                        withAntiJam(collector.feedShooter(), dpadDown)
                ),
                launcherServo.closeShooter(),               // Fecha o servo
                collector.stopCollector(),                  // Desliga o coletor
                instant(() -> currentState = RobotState.COLLECT) // Volta pro início
        );
    }
    private static final double AUTO_VISION_TIMEOUT_MS = 450.0;
    private static final int AUTO_VISION_MIN_FRAMES = 3;
    private static final double AUTO_SPINUP_TIMEOUT_MS = 4000.0;
    private static final double AUTO_SERVO_OPEN_MS = 200.0;
    private static final double AUTO_FEED_MS = 1200.0;

    /**
     * Descarta leituras em movimento e aguarda 3 frames inéditos da Limelight
     * (com teto rápido de segurança) antes de checar tags ou liberar o disparo.
     */
    public Command waitForFreshVisionCommand() {
        return sequential(
                instant(limelight::resetForFreshReading),
                race(
                        waitUntil(() -> limelight.hasFreshTargetFrames(AUTO_VISION_MIN_FRAMES)),
                        waitMs(AUTO_VISION_TIMEOUT_MS)
                )
        );
    }

    /**
     * Disparo automático completo: estabiliza a Limelight, aguarda launcher.isReady(),
     * abre o servo, alimenta o set e desliga ao final.
     */
    public Command shootAuto() {
        return createShootAutoCommand(true);
    }

    /**
     * Disparo automático após a visão já ter sido estabilizada previamente.
     */
    public Command shootAfterVisionAuto() {
        return createShootAutoCommand(false);
    }

    private Command createShootAutoCommand(boolean waitForVision) {
        return sequential(
                deadline(
                        sequential(
                                launcherServo.closeShooter(),
                                waitForVision ? waitForFreshVisionCommand() : instant(() -> {}),
                                instant(() -> launcher.setGoalRPM(limelight.getTargetRpm())),
                                race(
                                        waitUntil(launcher::isReady),
                                        waitMs(AUTO_SPINUP_TIMEOUT_MS)
                                ),
                                launcherServo.openShooter(),
                                waitMs(AUTO_SERVO_OPEN_MS),
                                race(
                                        waitMs(AUTO_FEED_MS),
                                        collector.feedShooter()
                                ),
                                launcherServo.closeShooter(),
                                collector.stopCollector()
                        ),
                        launcher.followRpmCommand(limelight::getTargetRpm)
                ),
                launcher.stopCommand()
        );
    }
    public Command collectAuto() {
        return parallel(
                launcherServo.closeShooter(),
                launcher.idleCommand(),
                collector.smartCollect(1.0, 0.7)

        );
    }

    public Command lowCollectAuto() {
        return parallel(
                launcherServo.closeShooter(),
                collector.expellCollect(0.3, 0.0)
                        .setEnd(interrupted -> collector.stopMotorsNow())
        );
    }

    /**
     * No Autônomo usando Pedro Pathing Follower, evita que os NextMotors do Drivetrain
     * sobrescrevam os motores do chassi durante o loop do NextFTC.
     */
    public void bindMechanismMotorsOnly() {
        bindMotors(
                collector.collectMotor1,
                collector.collectMotor2,
                launcher.rightLauncher,
                launcher.leftLauncher
        );
    }

    /**
     * Restaura todos os NextMotors do robô no loop (para TeleOp após Auto ou testes).
     */
    public void restoreAllMotors() {
        bindMotors(
                drivetrain.leftFront,
                drivetrain.rightFront,
                drivetrain.leftBack,
                drivetrain.rightBack,
                collector.collectMotor1,
                collector.collectMotor2,
                launcher.rightLauncher,
                launcher.leftLauncher
        );
    }

    @SuppressWarnings("deprecation")
    private static void bindMotors(NextMotor... motors) {
        EventLoop loop = NextMotor.Companion.getMotorEventLoop();
        loop.clear();
        for (NextMotor motor : motors) {
            loop.bind(motor::update);
        }
    }
}
