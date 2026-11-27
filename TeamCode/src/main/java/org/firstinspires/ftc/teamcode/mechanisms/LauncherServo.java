package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

@Config
public class LauncherServo implements Mechanism {

    // Ajuste conforme os limites programados no servo (0.0 a 1.0)
    public static double OPEN_POSITION = 1;
    public static double CLOSE_POSITION = 0.5;

    public final NextServo shootServo = new NextServo("ShootServo");

    public Command openShooter() {
        return instant(() -> shootServo.setPosition(OPEN_POSITION)).requiring(this);
    }

    public Command closeShooter() {
        return instant(() -> shootServo.setPosition(CLOSE_POSITION)).requiring(this);
    }

    public Command setPositionCommand(double position) {
        return instant(() -> shootServo.setPosition(position)).requiring(this);
    }
}
