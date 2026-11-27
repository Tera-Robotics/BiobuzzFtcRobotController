package org.firstinspires.ftc.teamcode.mechanisms;

import static dev.nextftc.units.Units.Rotations;
import static dev.nextftc.units.Units.RotationsPerMinute;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;

import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

/**
 * Lançador Flywheel Duplo 1:1 com caixa de 90°, controlado diretamente em RPM.
 */
@Config
public class Launcher implements Mechanism {

    private static final double TICKS_PER_REV = 28.0; // REV HD Hex sem redução
    public static final double IDLE_RPM = 1000.0;
    public static final double RPM_TOLERANCE = 100;

    // Ajustáveis ao vivo no FTC Dashboard (ganhos já na escala de RPM)
    public static boolean USE_BANG_BANG = true;
    public static double BANG_BANG_THRESHOLD_RPM = 100.0;
    public static double COAST_THRESHOLD_RPM = 20.0;
    //força inicial do motor para vencer o atrito 0.02
    public static double KS = 0.02;
    //tensão que mantem ele estável 0.00019
    public static double KV = 0.00019;
    //correção proporcional do motor 0.00015
    public static double KP = 0.002;

    public final NextMotor rightLauncher = new NextMotor("rightLauncher", Rotations.of(1.0 / TICKS_PER_REV));
    public final NextMotor leftLauncher = new NextMotor("leftLauncher", Rotations.of(1.0 / TICKS_PER_REV));

    public enum LauncherState { OFF, IDLE, SPINUP, READY }

    private double targetRPM = 0.0;
    private double currentRPM = 0.0;
    private boolean idle = false;
    private boolean inBangBang = false;
    private boolean inCoast = false;

    private double lastKs = Double.NaN;
    private double lastKv = Double.NaN;
    private double lastKp = Double.NaN;

    public Launcher() {
        syncVelocityConstantsIfChanged();
        rightLauncher.setDirection(NextMotor.Direction.REVERSE);
        leftLauncher.follow(rightLauncher, NextMotor.Direction.REVERSE);
        stop();
    }

    public void setGoalRPM(double rpm) {
        if (rpm <= 0) {
            stop();
            return;
        }
        boolean startingFromStopOrIdle = idle || targetRPM <= 0;
        idle = false;
        targetRPM = rpm;
        if (startingFromStopOrIdle) {
            applyControl();
        }
    }

    public void setIdle() {
        idle = true;
        inBangBang = false;
        inCoast = false;
        targetRPM = IDLE_RPM;
        syncVelocityConstantsIfChanged();
        rightLauncher.getVelocityPID().reset();
        rightLauncher.setVelocitySetpoint(RotationsPerMinute.of(IDLE_RPM));
    }

    public void stop() {
        idle = false;
        inBangBang = false;
        inCoast = false;
        targetRPM = 0.0;
        rightLauncher.getVelocityPID().reset();
        rightLauncher.setThrottle(0.0);
    }

    public boolean isReady() {
        return targetRPM > 0 && !idle && Math.abs(targetRPM - currentRPM) <= RPM_TOLERANCE;
    }

    public LauncherState getState() {
        if (targetRPM <= 0) return LauncherState.OFF;
        if (idle) return LauncherState.IDLE;
        return isReady() ? LauncherState.READY : LauncherState.SPINUP;
    }

    public double getCurrentRPM() {
        return currentRPM;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    @Override
    public void periodic() {
        currentRPM = rightLauncher.getEncoderVelocity().into(RotationsPerMinute);
        if (targetRPM <= 0) return;

        syncVelocityConstantsIfChanged();
        if (idle) {
            rightLauncher.setVelocitySetpoint(RotationsPerMinute.of(IDLE_RPM));
            return;
        }
        applyControl();
    }

    private void syncVelocityConstantsIfChanged() {
        if (KS == lastKs && KV == lastKv && KP == lastKp) return;
        rightLauncher.getVelocityConstants().setKS(KS);
        rightLauncher.getVelocityConstants().setKV(KV);
        rightLauncher.getVelocityConstants().setKP(KP);
        lastKs = KS;
        lastKv = KV;
        lastKp = KP;
    }

    private void applyControl() {
        if (!USE_BANG_BANG) {
            if (inBangBang || inCoast) {
                rightLauncher.getVelocityPID().reset();
                inBangBang = false;
                inCoast = false;
            }
            rightLauncher.setVelocitySetpoint(RotationsPerMinute.of(targetRPM));
            return;
        }

        double errorRPM = targetRPM - currentRPM;
        if (errorRPM > BANG_BANG_THRESHOLD_RPM) {
            inBangBang = true;
            inCoast = false;
            rightLauncher.setThrottle(1);
        } else if (errorRPM < -COAST_THRESHOLD_RPM || (inCoast && errorRPM < 0.0)) {
            // Solta por inércia logo acima do alvo e só religa ao voltar <= targetRPM, evitando embalar e reduzindo trancos na caixa de 90°
            inBangBang = true;
            inCoast = true;
            rightLauncher.setThrottle(0.0);
        } else {
            inCoast = false;
            if (inBangBang) {
                rightLauncher.getVelocityPID().reset();
                inBangBang = false;
            }
            rightLauncher.setVelocitySetpoint(RotationsPerMinute.of(targetRPM));
        }
    }

    public Command setRpmCommand(double rpm) {
        return instant(() -> setGoalRPM(rpm));
    }

    /**
     * Atualiza continuamente o RPM alvo enquanto o comando estiver ativo (sem desligar ao terminar),
     * mantendo o último RPM travado na transição para o estado de disparo.
     */
    public CommandBuilder followRpmCommand(DoubleSupplier rpmSupplier) {
        Runnable updateRpm = () -> setGoalRPM(rpmSupplier.getAsDouble());
        return Command.build()
                .setStart(updateRpm)
                .setExecute(updateRpm)
                .requiring(this);
    }

    public Command idleCommand() {
        return instant(this::setIdle);
    }

    public Command stopCommand() {
        return instant(this::stop);
    }
}
