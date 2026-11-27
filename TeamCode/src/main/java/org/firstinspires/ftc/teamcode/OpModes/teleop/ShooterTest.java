package org.firstinspires.ftc.teamcode.OpModes.teleop;

import static com.pedropathing.ivy.commands.Commands.instant;
import static dev.nextftc.units.Units.RotationsPerMinute;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Limelight;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.util.EventLoop;

@NextTeleop(name = "Teste Shooter", group = "Teste")
public class ShooterTest extends NextOpMode {

    private final Robot robot;
    private final CommandGamepad driver;
    private final FtcDashboard dashboard = FtcDashboard.getInstance();
    private final ShooterShotTracker shotTracker = new ShooterShotTracker();
    private double targetRpm = 2200;
    private boolean useLimelightRpm = false;

    public ShooterTest(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.driver = new CommandGamepad(gamepad1);
        robot.limelight.initVision(hardwareMap);
    }

    /**
     * Todo NextMotor criado (inclusive os do Robot.java) se registra num loop ESTÁTICO
     * (NextMotor.motorEventLoop) que o NextFTC executa a cada ciclo. Motores que não estão na
     * configuração do Control Hub (drivetrain, coletor) dão erro quando esse loop roda.
     * Aqui deixamos no loop apenas os motores informados.
     */
    private void bindOnly(NextMotor... motors) {
        EventLoop loop = NextMotor.Companion.getMotorEventLoop();
        loop.clear();
        for (NextMotor m : motors) {
            loop.bind(m::update);
        }
    }

    @Override
    public void start() {
        // Só os motores do shooter e os 2 motores do coletor são atualizados neste teste
        bindOnly(
                robot.launcher.rightLauncher,
                robot.launcher.leftLauncher,
                robot.collector.collectMotor1,
                robot.collector.collectMotor2
        );

        // A: liga/desliga o flywheel (segue o RPM manual ou interpolado da Limelight)
        driver.a().toggleOnTrue(
                robot.launcher.followRpmCommand(() -> useLimelightRpm ? robot.limelight.getTargetRpm() : targetRpm)
                        .setEnd(interrupted -> robot.launcher.stop())
        );

        // Left Bumper: alterna entre RPM manual (calibração) e RPM automático (InterpolatingMap)
        driver.leftBumper().onTrue(instant(() -> useLimelightRpm = !useLimelightRpm));

        // B: liga/desliga os 2 motores do coletor juntos no mesmo comando
        driver.b().toggleOnTrue(
                robot.collector.expellCollect(0.6, 0.8)
                        .setEnd(interrupted -> {
                            robot.collector.collectMotor1.setThrottle(0.0);
                            robot.collector.collectMotor2.setThrottle(0.0);
                        })
                        .requiring(robot.collector)
        );
        driver.x().toggleOnTrue(
                robot.launcherServo.openShooter()
        );
        driver.y().toggleOnTrue(
                robot.launcherServo.closeShooter()
        );

        // DPAD Cima/Baixo ajusta ±100 RPM; Esq/Dir ajusta fino ±25 RPM
        driver.dpadUp().onTrue(instant(() -> targetRpm += 100));
        driver.dpadDown().onTrue(instant(() -> targetRpm -= 100));
        driver.dpadRight().onTrue(instant(() -> targetRpm += 25));
        driver.dpadLeft().onTrue(instant(() -> targetRpm -= 25));
    }

    @Override
    public void periodic() {
        double activeTarget = robot.launcher.getTargetRPM();
        double rightRpm = robot.launcher.rightLauncher.getEncoderVelocity().into(RotationsPerMinute);
        double leftRpm = robot.launcher.leftLauncher.getEncoderVelocity().into(RotationsPerMinute);
        double avgRpm = (rightRpm + leftRpm) / 2.0;
        double errorRpm = activeTarget - avgRpm;
        double power = robot.launcher.rightLauncher.getThrottle();

        double distanceM = robot.limelight.getDistanceMeters();
        double rawDistanceM = robot.limelight.getRawDistanceMeters();
        double tableRpm = robot.limelight.getTargetRpm();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("RPM Alvo", activeTarget);
        packet.put("RPM Tabela Limelight", tableRpm);
        packet.put("Distancia Limelight Crua (m)", Double.isNaN(rawDistanceM) ? -1.0 : rawDistanceM);
        packet.put("Distancia Limelight (m)", Double.isNaN(distanceM) ? -1.0 : distanceM);
        packet.put("Limelight Tag Visivel (1=SIM)", robot.limelight.hasLiveTarget() ? 1.0 : 0.0);
        packet.put("RPM Encoder Direito", rightRpm);
        packet.put("RPM Encoder Esquerdo", leftRpm);
        packet.put("RPM Encoder Media", avgRpm);
        packet.put("Erro RPM", errorRpm);
        packet.put("Potencia Aplicada", power);
        shotTracker.update(activeTarget, avgRpm);
        shotTracker.addToPacket(packet);
        dashboard.sendTelemetryPacket(packet);

        telemetry.addData("Modo (LB)", useLimelightRpm ? "LIMELIGHT (InterpolatingMap)" : "MANUAL (Calibracao)");
        telemetry.addData("RPM Manual (Dpad +-100 / +-25)", "%.0f", targetRpm);
        telemetry.addData("Limelight", !robot.limelight.isVisionEnabled() ? "NAO DETECTADA NO HARDWARE"
                : (robot.limelight.hasLiveTarget() ? String.format("TAG %d (G%d) | ty=%.2f | tx=%.2f | inv=%s",
                        robot.limelight.getLastTagId(), robot.limelight.getLastActiveGroup(),
                        robot.limelight.getLastTyDeg(), robot.limelight.getLastTxDeg(),
                        Limelight.INVERT_TY ? "ON" : "OFF")
                : (robot.limelight.isUsingMemoryFallback() ? "MEMORIA (tag perdida)" : "SEM TAG (fallback)")));
        telemetry.addData("Diag Vision", "%s | pipe=%d (%s) | v=%d | ty=%.2f",
                robot.limelight.getDiagnosticStatus(),
                robot.limelight.getLastPipelineIndex(),
                robot.limelight.getLastPipelineType(),
                robot.limelight.isLastRawValid() ? 1 : 0,
                robot.limelight.getLastTyDeg());
        telemetry.addData("Distancia (m)", Double.isNaN(distanceM) ? "---" : "%.3f m (crua: %.3f m)", distanceM, rawDistanceM);
        telemetry.addData("RPM Sugerido Tabela", "%.0f RPM", tableRpm);
        telemetry.addData("Estado", robot.launcher.getState());
        telemetry.addData("RPM real (Dir / Esq)", "%.0f / %.0f", rightRpm, leftRpm);
        telemetry.addData("Pronto?", robot.launcher.isReady() ? "SIM" : "AGUARDE");
        telemetry.addData("Coletor (M1 / M2)", "%.2f / %.2f",
                robot.collector.collectMotor1.getThrottle(),
                robot.collector.collectMotor2.getThrottle());
        shotTracker.addToTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void end() {
        robot.limelight.stopVision();

        // Garante que o último comando de potência seja zero
        robot.launcher.stop();
        robot.launcher.rightLauncher.update();
        robot.launcher.leftLauncher.update();

        robot.collector.collectMotor1.setThrottle(0.0);
        robot.collector.collectMotor1.update();
        robot.collector.collectMotor2.setThrottle(0.0);
        robot.collector.collectMotor2.update();

        // Restaura TODOS os motores do Robot no loop, para o MainTeleop continuar funcionando
        bindOnly(
                robot.drivetrain.leftFront, robot.drivetrain.rightFront,
                robot.drivetrain.leftBack, robot.drivetrain.rightBack,
                robot.collector.collectMotor1, robot.collector.collectMotor2,
                robot.launcher.rightLauncher, robot.launcher.leftLauncher
        );
    }
}
