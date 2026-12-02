package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import dev.nextftc.hardware.actuators.NextCRServo;
import dev.nextftc.robot.Mechanism;

/**
 * Aciona os dois servos contínuos (CRServo) da rampa da flor por tempo, com o direito invertido.
 */
@Config
public class FlowerServos implements Mechanism {

    // Ajuste sinal (+/-) e duração separada (descer vs subir) no Dashboard; rampServo2 já é invertido
    public static double CR_DEPLOY_POWER = -1.0;
    public static double CR_RETURN_POWER = 1.0;
    public static double CR_DEPLOY_TIME_MS = 900.0;
    public static double CR_RETURN_TIME_MS = 900.0;

    public final NextCRServo rampServo1 = new NextCRServo("flowerServoLeft");
    public final NextCRServo rampServo2 = new NextCRServo("flowerServoRight").reverse();
    private boolean rampDeployed = false;
    private boolean crPowerActive = false;

    public boolean isRampDeployed() {
        return rampDeployed;
    }

    public void resetToNormalNow() {
        stopCrServoNow();
        rampDeployed = false;
    }

    public void stopCrServoNow() {
        rampServo1.setPower(0.0);
        rampServo2.setPower(0.0);
        crPowerActive = false;
    }

    public void stopCrServoIfRunning() {
        if (crPowerActive) {
            stopCrServoNow();
        }
    }

    private void setCrPower(double power) {
        rampServo1.setPower(power);
        rampServo2.setPower(power);
        crPowerActive = Math.abs(power) >= 1e-3;
    }

    public Command deployRamp() {
        return moveRampCommand(() -> true);
    }

    public Command backToNormalPos() {
        return moveRampCommand(() -> false);
    }

    public Command toggleRamp() {
        return moveRampCommand(() -> !rampDeployed);
    }

    public Command manualCrServoCommand(DoubleSupplier powerSupplier) {
        return Command.build()
                .setStart(() -> setCrPower(powerSupplier.getAsDouble()))
                .setExecute(() -> setCrPower(powerSupplier.getAsDouble()))
                .setEnd(endCondition -> stopCrServoNow())
                .requiring(this);
    }

    private Command moveRampCommand(BooleanSupplier shouldDeploySupplier) {
        final long[] stopAtMs = {0L};
        final boolean[] movingCr = {false};

        return Command.build()
                .setStart(() -> {
                    boolean targetDeployed = shouldDeploySupplier.getAsBoolean();
                    if (targetDeployed == rampDeployed) {
                        movingCr[0] = false;
                        stopCrServoNow();
                        return;
                    }

                    rampDeployed = targetDeployed;
                    double crPower = targetDeployed ? CR_DEPLOY_POWER : CR_RETURN_POWER;
                    double moveMs = Math.max(0.0, targetDeployed ? CR_DEPLOY_TIME_MS : CR_RETURN_TIME_MS);
                    if (moveMs <= 0.0 || Math.abs(crPower) < 1e-3) {
                        movingCr[0] = false;
                        stopCrServoNow();
                    } else {
                        movingCr[0] = true;
                        stopAtMs[0] = System.currentTimeMillis() + Math.round(moveMs);
                        setCrPower(crPower);
                    }
                })
                .setExecute(() -> {
                    if (movingCr[0] && System.currentTimeMillis() >= stopAtMs[0]) {
                        movingCr[0] = false;
                        stopCrServoNow();
                    }
                })
                .setDone(() -> !movingCr[0] || System.currentTimeMillis() >= stopAtMs[0])
                .setEnd(endCondition -> {
                    movingCr[0] = false;
                    stopCrServoNow();
                })
                .requiring(this);
    }
}
