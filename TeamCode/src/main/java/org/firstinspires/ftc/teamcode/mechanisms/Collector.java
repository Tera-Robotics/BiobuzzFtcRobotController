package org.firstinspires.ftc.teamcode.mechanisms;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static dev.nextftc.units.Units.Amperes;

import androidx.annotation.NonNull;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;

import dev.nextftc.control.filters.Debouncer;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Collector implements Mechanism {
    public static final double STALL_CURRENT_AMPS = 5.0;

    public final NextMotor collectMotor1 = new NextMotor("collectMotor1");
    public final NextMotor collectMotor2 = new NextMotor("collectMotor2");

    // Debouncer recebe segundos: 1.0 = 1000ms
    private final Debouncer motor2StallDebouncer = new Debouncer(1.0);
    private boolean motor2Loaded = false;
    private long m2StartTime = 0;

    public Collector() {
        collectMotor1.setDirection(NextMotor.Direction.REVERSE);
        collectMotor2.setDirection(NextMotor.Direction.REVERSE);

        setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setZeroPowerBehavior(NextMotor.ZeroPowerBehavior behavior) {
        collectMotor1.setZeroPowerBehavior(behavior);
        collectMotor2.setZeroPowerBehavior(behavior);
    }

    @NonNull
    @Override
    public Command getDefaultCommand() {
        return holdStopped();
    }

    public boolean isMotor1Stalled() {
        return collectMotor1.getCurrent().into(Amperes) > STALL_CURRENT_AMPS;
    }

    public boolean isMotor2CurrentHigh() {
        return collectMotor2.getCurrent().into(Amperes) > STALL_CURRENT_AMPS;
    }

    public boolean isMotor2Stalled() {
        return motor2Loaded || isMotor2CurrentHigh();
    }

    public boolean isMotor2Loaded() {
        return motor2Loaded;
    }

    public boolean isFull() {
        return motor2Loaded;
    }

    public void resetLoaded() {
        m2StartTime = System.currentTimeMillis();
        motor2Loaded = false;
        motor2StallDebouncer.calculate(false);
    }

    public void stopMotorsNow() {
        collectMotor1.setThrottle(0.0);
        collectMotor2.setThrottle(0.0);
    }

    private void runSmartCollect(double t1, double t2) {
        // M1 roda contínuo com força total t1
        collectMotor1.setThrottle(t1);

        // M2 roda até detectar stall por corrente sustentada (> STALL_CURRENT_AMPS)
        if (!motor2Loaded) {
            // Janela de tolerância inicial de 300ms para ignorar inrush da partida
            boolean pastGracePeriod = (System.currentTimeMillis() - m2StartTime) > 300;
            boolean stalled = pastGracePeriod && motor2StallDebouncer.calculate(isMotor2CurrentHigh());

            if (stalled) {
                motor2Loaded = true;
                collectMotor2.setThrottle(0.0);
            } else {
                collectMotor2.setThrottle(t2);
            }
        } else {
            collectMotor2.setThrottle(0.0);
        }
    }

    public Command smartCollect(double t1, double t2) {
        return Command.build()
                .setStart(() -> {
                    resetLoaded();
                    runSmartCollect(t1, t2);
                })
                .setExecute(() -> runSmartCollect(t1, t2))
                .setEnd(interrupted -> stopMotorsNow())
                .requiring(this);
    }

    public CommandBuilder expellCollect(double throttle1, double throttle2) {
        return infinite(() -> {
            collectMotor1.setThrottle(throttle1);
            collectMotor2.setThrottle(throttle2);
        }).requiring(this);
    }

    public Command feedShooter() {
        return expellCollect(0.8, 0.8);
    }

    public Command stopCollector() {
        return instant(() -> {
            resetLoaded();
            stopMotorsNow();
        }).requiring(this);
    }

    public Command holdStopped() {
        return infinite(this::stopMotorsNow).requiring(this);
    }
}
