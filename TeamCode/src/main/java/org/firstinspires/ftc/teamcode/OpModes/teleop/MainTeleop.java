package org.firstinspires.ftc.teamcode.OpModes.teleop;

import static dev.nextftc.units.Units.Amperes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Limelight;

import dev.nextftc.control.filters.Debouncer;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;

@Config
@NextTeleop(name = "TeleOp Principal", group = "TeleOp")
public class MainTeleop extends NextOpMode {

    public enum LabTagGroup {
        AUTO_FROM_LAST_OPMODE,
        RED,
        BLUE
    }

    // Padrão AUTO_FROM_LAST_OPMODE herda do último autônomo; em testes no laboratório, altere no Dashboard ou pelo D-Pad durante o INIT
    public static LabTagGroup LAB_TAG_GROUP = LabTagGroup.AUTO_FROM_LAST_OPMODE;

    // Ativo para captura no AdvantageScope/FTC Dashboard; desative para máxima taxa de loop em competição
    public static boolean ENABLE_ADVANTAGESCOPE_TELEMETRY = false;

    private static final Gamepad.RumbleEffect READY_RUMBLE_EFFECT = new Gamepad.RumbleEffect.Builder()
            .addStep(1.0, 1.0, 300)
            .addStep(1.0, 1.0, 300)
            .build();

    private final Robot robot;
    private final CommandGamepad driver;
    private final FtcDashboard dashboard = FtcDashboard.getInstance();
    private final VoltageSensor batteryVoltageSensor;
    private final boolean inheritedUseBlueTags;
    private LabTagGroup lastAppliedTagGroup;

    public MainTeleop(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.driver = new CommandGamepad(gamepad1);

        this.inheritedUseBlueTags = Limelight.USE_BLUE_TAGS;
        applyLabTagGroup(LAB_TAG_GROUP);

        VoltageSensor foundVoltageSensor = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            foundVoltageSensor = sensor;
            break;
        }
        this.batteryVoltageSensor = foundVoltageSensor;

        // Garante todos os NextMotors ativos (caso venha dos autônomos ou ShooterTest)
        robot.restoreAllMotors();

        // Configura o NextPinpoint e a NextLimelight no INIT
        robot.drivetrain.initPinpoint(true);
        robot.limelight.initVision(hardwareMap);
    }

    private void syncLabTagGroupIfChanged() {
        if (LAB_TAG_GROUP != null && LAB_TAG_GROUP != lastAppliedTagGroup) {
            applyLabTagGroup(LAB_TAG_GROUP);
        }
    }

    private void applyLabTagGroup(LabTagGroup group) {
        LabTagGroup resolved = group != null ? group : LabTagGroup.AUTO_FROM_LAST_OPMODE;
        lastAppliedTagGroup = resolved;
        if (resolved == LabTagGroup.RED) {
            Limelight.USE_BLUE_TAGS = false;
        } else if (resolved == LabTagGroup.BLUE) {
            Limelight.USE_BLUE_TAGS = true;
        } else {
            Limelight.USE_BLUE_TAGS = inheritedUseBlueTags;
        }
    }

    @Override
    public void disabledPeriodic() {
        // Permite escolher RED/BLUE direto pelo controle no laboratório durante o INIT (sem risco durante a partida)
        if (gamepad1.dpad_left) {
            LAB_TAG_GROUP = LabTagGroup.RED;
        } else if (gamepad1.dpad_right) {
            LAB_TAG_GROUP = LabTagGroup.BLUE;
        } else if (gamepad1.dpad_up) {
            LAB_TAG_GROUP = LabTagGroup.AUTO_FROM_LAST_OPMODE;
        }

        syncLabTagGroupIfChanged();
        telemetry.addData("Filtro Tags (Esq=RED | Dir=BLUE | Cima=AUTO)", "%s (%s)",
                LAB_TAG_GROUP, Limelight.USE_BLUE_TAGS ? "BLUE" : "RED");
        telemetry.addData("Tags Limelight", "P%d | G1=[%s] | G2=[%s]",
                Limelight.getActivePipelineIndex(),
                Limelight.getActiveGroup1TagIds(),
                Limelight.getActiveGroup2TagIds());
        telemetry.update();
    }

    @Override
    public void start() {
        syncLabTagGroupIfChanged();
        telemetry.addData("Tags Limelight", "%s (%s) -> P%d | G1=[%s] | G2=[%s]",
                LAB_TAG_GROUP,
                Limelight.USE_BLUE_TAGS ? "BLUE" : "RED",
                Limelight.getActivePipelineIndex(),
                Limelight.getActiveGroup1TagIds(),
                Limelight.getActiveGroup2TagIds());
        telemetry.update();

        // 1. Tração Mecanum Field-Centric usando o heading do NextPinpoint
        robot.drivetrain.driveFieldCentric(
                gamepad1,
                robot.drivetrain::getHeadingRadians
        ).schedule();

        // 2. Slow mode no Left Bumper
        driver.leftBumper()
                .onTrue(Commands.instant(() -> DriveCommands.setScalar(0.4)))
                .onFalse(Commands.instant(() -> DriveCommands.setScalar(1)));

        // 2.5. R1 alterna a rampa da flor (abaixa se levantada, levanta se abaixada)
        driver.rightBumper()
                .onTrue(robot.flowerServos.toggleRamp());

        // 3. Anti-Gargalo: Segurou DPAD DOWN cospe a peça; ao soltar retorna imediatamente ao estado ativo
        robot.handleState(
                () -> gamepad1.x,
                () -> gamepad1.dpad_down
        ).schedule();

        // 4. Aviso tátil no PS5 (dois pulsos curtos) assim que atingir o RPM alvo em PREPARE
        new Trigger(() -> robot.getCurrentState() == RobotState.PREPARE && robot.launcher.isReady())
                .debounce(0.06, Debouncer.DebounceType.BOTH)
                .onTrue(Commands.instant(() -> gamepad1.runRumbleEffect(READY_RUMBLE_EFFECT)))
                .onFalse(Commands.instant(gamepad1::stopRumble));

        // 5. Botão Back opcional para zerar a frente do Field-Centric em quadra
        driver.back().onTrue(Commands.instant(robot.drivetrain.pinpoint::resetPosAndIMU));
    }

    @Override
    public void periodic() {
        syncLabTagGroupIfChanged();

        if (!ENABLE_ADVANTAGESCOPE_TELEMETRY) {
            return;
        }

        double collectorM1Current = robot.collector.collectMotor1.getCurrent().into(Amperes);
        double collectorM2Current = robot.collector.collectMotor2.getCurrent().into(Amperes);
        double collectorTotalCurrent = collectorM1Current + collectorM2Current;

        double shooterRightCurrent = robot.launcher.rightLauncher.getCurrent().into(Amperes);
        double shooterLeftCurrent = robot.launcher.leftLauncher.getCurrent().into(Amperes);
        double shooterTotalCurrent = shooterRightCurrent + shooterLeftCurrent;

        double batteryVoltage = batteryVoltageSensor != null ? batteryVoltageSensor.getVoltage() : 0.0;

        /*TelemetryPacket packet = new TelemetryPacket(false);
        packet.put("Estado/Nome", robot.getCurrentState().name());
        packet.put("Estado/Codigo", robot.getCurrentState().ordinal());

        packet.put("Coletor/Motor1Throttle", robot.collector.collectMotor1.getThrottle());
        packet.put("Coletor/Motor2Throttle", robot.collector.collectMotor2.getThrottle());
        packet.put("Coletor/Motor1CorrenteA", collectorM1Current);
        packet.put("Coletor/Motor2CorrenteA", collectorM2Current);
        packet.put("Coletor/CorrenteTotalA", collectorTotalCurrent);

        packet.put("Shooter/Estado", robot.launcher.getState().name());
        packet.put("Shooter/RPM", robot.launcher.getCurrentRPM());
        packet.put("Shooter/RPMAlvo", robot.launcher.getTargetRPM());
        packet.put("Shooter/Throttle", robot.launcher.rightLauncher.getThrottle());
        packet.put("Shooter/DireitoCorrenteA", shooterRightCurrent);
        packet.put("Shooter/EsquerdoCorrenteA", shooterLeftCurrent);
        packet.put("Shooter/CorrenteTotalA", shooterTotalCurrent);

        packet.put("Energia/TensaoBateriaV", batteryVoltage);
        packet.put("Energia/PotenciaColetorW", batteryVoltage * collectorTotalCurrent);
        packet.put("Energia/PotenciaShooterW", batteryVoltage * shooterTotalCurrent);
        packet.put("Energia/CorrenteMecanismosA", collectorTotalCurrent + shooterTotalCurrent);
        dashboard.sendTelemetryPacket(packet);*/
    }

    @Override
    public void end() {
        gamepad1.stopRumble();
        robot.flowerServos.stopCrServoIfRunning();
        robot.collector.stopMotorsNow();
        robot.launcher.stop();
        robot.currentState = RobotState.COLLECT;
        robot.drivetrain.disablePinpoint();
        robot.limelight.stopVision();
        DriveCommands.setScalar(1.0);
    }
}
