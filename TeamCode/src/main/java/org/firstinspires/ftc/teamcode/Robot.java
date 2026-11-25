package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.match;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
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

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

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
}
