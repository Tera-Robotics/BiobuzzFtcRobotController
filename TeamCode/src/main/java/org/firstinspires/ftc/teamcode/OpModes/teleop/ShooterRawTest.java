package org.firstinspires.ftc.teamcode.OpModes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Config
@TeleOp(name = "Teste Shooter Cru (Dashboard)", group = "Teste")
public class ShooterRawTest extends LinearOpMode {

    // REV HD Hex sem redução = 28 ticks por volta
    private static final double TICKS_PER_REV = 28.0;

    // Ajustáveis ao vivo pelo FTC Dashboard
    public static double TARGET_RPM = 2200.0;
    public static double MAX_RPM_LIVRE = 2500; // Ajuste no Dashboard se em vazio o RPM ficar longe do alvo em malha aberta
    public static boolean USAR_MALHA_HUB = false; // false = SEM malha (setPower), true = COM malha interna (setVelocity)

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        DcMotorEx rightLauncher = hardwareMap.get(DcMotorEx.class, "rightLauncher");
        DcMotorEx leftLauncher = hardwareMap.get(DcMotorEx.class, "leftLauncher");

        rightLauncher.setDirection(DcMotorSimple.Direction.REVERSE);
        leftLauncher.setDirection(DcMotorSimple.Direction.REVERSE);
        rightLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        DcMotorEx collectMotor1 = null;
        if (hardwareMap.dcMotor.contains("collectMotor1")) {
            collectMotor1 = hardwareMap.get(DcMotorEx.class, "collectMotor1");
            collectMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
            collectMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        DcMotorEx collectMotor2 = null;
        if (hardwareMap.dcMotor.contains("collectMotor2")) {
            collectMotor2 = hardwareMap.get(DcMotorEx.class, "collectMotor2");
            collectMotor2.setDirection(DcMotorSimple.Direction.REVERSE);
            collectMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }


        FtcDashboard dashboard = FtcDashboard.getInstance();
        ShooterShotTracker shotTracker = new ShooterShotTracker();

        boolean shooterAtivo = false;
        boolean coletorAtivo = false;
        DcMotor.RunMode lastMode = null;

        telemetry.addLine("Pronto! Modo inicial: SEM MALHA DE CONTROLE.");
        telemetry.addLine("A: Liga/Desliga Shooter | B: Liga/Desliga Coletor M1");
        telemetry.addLine("X: Alterna SEM MALHA <-> COM MALHA (Hub) | DPAD: +-100 RPM");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                shooterAtivo = !shooterAtivo;
            }
            if (gamepad1.bWasPressed() && collectMotor1 != null && collectMotor2 != null) {
                coletorAtivo = !coletorAtivo;
            }
            if (gamepad1.xWasPressed()) {
                USAR_MALHA_HUB = !USAR_MALHA_HUB;
            }
            if (gamepad1.dpadUpWasPressed()) {
                TARGET_RPM += 100.0;
            }
            if (gamepad1.dpadDownWasPressed()) {
                TARGET_RPM = Math.max(0.0, TARGET_RPM - 100.0);
            }

            if (shooterAtivo) {
                if (USAR_MALHA_HUB) {
                    if (lastMode != DcMotor.RunMode.RUN_USING_ENCODER) {
                        rightLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                        leftLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                        lastMode = DcMotor.RunMode.RUN_USING_ENCODER;
                    }
                    double targetTicksPerSec = TARGET_RPM * TICKS_PER_REV / 60.0;
                    rightLauncher.setVelocity(targetTicksPerSec);
                    leftLauncher.setVelocity(targetTicksPerSec);
                } else {
                    if (lastMode != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                        rightLauncher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        leftLauncher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        lastMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
                    }
                    double openLoopPower = Math.min(0.4, Math.max(0.0, TARGET_RPM / MAX_RPM_LIVRE));
                    rightLauncher.setPower(openLoopPower);
                    leftLauncher.setPower(openLoopPower);
                }
            } else {
                if (lastMode != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    rightLauncher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    leftLauncher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    lastMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
                }
                rightLauncher.setPower(0.0);
                leftLauncher.setPower(0.0);
            }

            if (collectMotor1 != null && collectMotor2 != null) {
                collectMotor1.setPower(coletorAtivo ? 0.8 : 0.0);
                collectMotor2.setPower(coletorAtivo ? 0.8 : 0.0);
            }

            double rightRpm = rightLauncher.getVelocity() * 60.0 / TICKS_PER_REV;
            double leftRpm = leftLauncher.getVelocity() * 60.0 / TICKS_PER_REV;
            double avgRpm = (rightRpm + leftRpm) / 2.0;
            double activeTarget = shooterAtivo ? TARGET_RPM : 0.0;
            double errorRpm = activeTarget - avgRpm;
            double currentPower = rightLauncher.getPower();

            shotTracker.update(activeTarget, avgRpm);

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("RPM Alvo", activeTarget);
            packet.put("RPM Encoder Direito", rightRpm);
            packet.put("RPM Encoder Esquerdo", leftRpm);
            packet.put("RPM Encoder Media", avgRpm);
            packet.put("Erro RPM", errorRpm);
            packet.put("Potencia Aplicada", currentPower);
            packet.put("Com Malha Hub (1=SIM 0=NAO)", USAR_MALHA_HUB ? 1.0 : 0.0);
            shotTracker.addToPacket(packet);
            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("Modo", USAR_MALHA_HUB ? "COM MALHA (Hub setVelocity)" : "SEM MALHA (Open-Loop setPower)");
            telemetry.addData("Shooter", shooterAtivo ? "LIGADO" : "DESLIGADO");
            telemetry.addData("RPM Alvo", "%.0f", activeTarget);
            telemetry.addData("RPM Encoder (Dir / Esq)", "%.0f / %.0f", rightRpm, leftRpm);
            telemetry.addData("Erro RPM", "%.0f", errorRpm);
            telemetry.addData("Potencia", "%.2f", currentPower);
            if (collectMotor1 != null) {
                telemetry.addData("Coletor M1", coletorAtivo ? "LIGADO (0.8)" : "DESLIGADO");
            }
            shotTracker.addToTelemetry(telemetry);
            telemetry.update();
        }
    }
}
