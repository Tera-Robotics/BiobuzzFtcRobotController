package org.firstinspires.ftc.teamcode.OpModes.teleop;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Detecta tiros pela queda de RPM e mede a queda máxima e o tempo de recuperação até o setpoint.
 */
final class ShooterShotTracker {

    private static final double MIN_ARM_RPM = 400.0;
    private static final double ARM_SETPOINT_BAND_RPM = 120.0;
    private static final double ARM_STABLE_MS = 250.0;
    private static final double CRUISE_ARM_MS = 600.0;
    private static final double DROP_TRIGGER_RPM = 75.0;
    private static final double RECOVERY_TOLERANCE_RPM = 50.0;
    private static final double RECOVERY_TIMEOUT_MS = 3500.0;

    private double lastTarget = 0.0;
    private double emaRpm = 0.0;
    private boolean emaInitialized = false;

    private boolean armed = false;
    private long stableSinceNs = 0L;
    private double preShotRpm = 0.0;

    private boolean inShot = false;
    private long shotStartNs = 0L;
    private double minRpmInShot = 0.0;

    private int shotCount = 0;
    private double lastDropRpm = 0.0;
    private double lastDropFromSetpointRpm = 0.0;
    private double lastRecoveryMs = 0.0;
    private double currentRecoveryMs = 0.0;
    private boolean recoveryTimedOut = false;

    void update(double activeTarget, double rawRpm) {
        long nowNs = System.nanoTime();

        if (!emaInitialized) {
            emaRpm = rawRpm;
            emaInitialized = true;
        } else {
            emaRpm = 0.25 * rawRpm + 0.75 * emaRpm;
        }

        if (activeTarget <= 0.0 || Math.abs(activeTarget - lastTarget) > 1.0) {
            lastTarget = activeTarget;
            armed = false;
            inShot = false;
            stableSinceNs = 0L;
            currentRecoveryMs = 0.0;
            return;
        }

        if (!inShot) {
            if (!armed) {
                boolean nearSetpoint = Math.abs(activeTarget - emaRpm) <= ARM_SETPOINT_BAND_RPM;
                boolean steadyCruise = rawRpm >= MIN_ARM_RPM && Math.abs(emaRpm - rawRpm) <= 45.0;

                if (nearSetpoint || steadyCruise) {
                    if (stableSinceNs == 0L) {
                        stableSinceNs = nowNs;
                    }
                    double stableMs = (nowNs - stableSinceNs) / 1_000_000.0;
                    double requiredMs = nearSetpoint ? ARM_STABLE_MS : CRUISE_ARM_MS;
                    if (stableMs >= requiredMs) {
                        armed = true;
                        preShotRpm = emaRpm;
                    }
                } else {
                    stableSinceNs = 0L;
                }
            } else {
                // Só acompanha pequenas derivas lentas; não desce junto com a queda de um tiro
                if (Math.abs(emaRpm - preShotRpm) < 35.0) {
                    preShotRpm = 0.05 * emaRpm + 0.95 * preShotRpm;
                }

                if ((preShotRpm - emaRpm) >= DROP_TRIGGER_RPM) {
                    inShot = true;
                    armed = false;
                    recoveryTimedOut = false;
                    shotCount++;
                    shotStartNs = nowNs;
                    minRpmInShot = rawRpm;
                    lastDropRpm = Math.max(0.0, preShotRpm - rawRpm);
                    lastDropFromSetpointRpm = Math.max(0.0, activeTarget - rawRpm);
                    currentRecoveryMs = 0.0;
                }
            }
        } else {
            if (rawRpm < minRpmInShot) {
                minRpmInShot = rawRpm;
            }
            lastDropRpm = Math.max(lastDropRpm, preShotRpm - minRpmInShot);
            lastDropFromSetpointRpm = Math.max(lastDropFromSetpointRpm, activeTarget - minRpmInShot);
            currentRecoveryMs = (nowNs - shotStartNs) / 1_000_000.0;

            if (currentRecoveryMs >= 40.0 && rawRpm >= activeTarget - RECOVERY_TOLERANCE_RPM) {
                lastRecoveryMs = currentRecoveryMs;
                recoveryTimedOut = false;
                inShot = false;
                stableSinceNs = 0L;
            } else if (currentRecoveryMs >= RECOVERY_TIMEOUT_MS) {
                lastRecoveryMs = -1.0;
                recoveryTimedOut = true;
                inShot = false;
                stableSinceNs = 0L;
            }
        }
    }

    void addToPacket(TelemetryPacket packet) {
        packet.put("Queda Tiro (RPM)", lastDropRpm);
        packet.put("Queda vs Setpoint (RPM)", lastDropFromSetpointRpm);
        packet.put("Tempo Recuperacao (ms)", inShot ? currentRecoveryMs : lastRecoveryMs);
        packet.put("Tiros Detectados", (double) shotCount);
        packet.put("Em Recuperacao (1=SIM 0=NAO)", inShot ? 1.0 : 0.0);
    }

    void addToTelemetry(Telemetry telemetry) {
        telemetry.addData("Tiros Detectados", shotCount);
        telemetry.addData("Queda Ultimo Tiro", "%.0f RPM (vs alvo: %.0f RPM)", lastDropRpm, lastDropFromSetpointRpm);
        if (inShot) {
            telemetry.addData("Recuperacao Setpoint", "%.0f ms (em andamento...)", currentRecoveryMs);
        } else if (recoveryTimedOut) {
            telemetry.addData("Recuperacao Setpoint", "NAO ATINGIU (> %.0f ms)", RECOVERY_TIMEOUT_MS);
        } else if (shotCount > 0) {
            telemetry.addData("Recuperacao Setpoint", "%.0f ms", lastRecoveryMs);
        } else {
            telemetry.addData("Recuperacao Setpoint", armed ? "Armado (aguardando tiro)" : "Estabilizando...");
        }
    }
}
