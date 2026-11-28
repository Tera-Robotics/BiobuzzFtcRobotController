package org.firstinspires.ftc.teamcode.mechanisms;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

import java.util.LinkedHashMap;
import java.util.function.BooleanSupplier;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextCRServo;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.branch;
public class FlowerServos implements Mechanism {

    public final NextServo rampServo1 = new NextServo("FlowerServo1");
    public final NextServo rampServo2 = new NextServo("FlowerServo2");
    public static double DEPLOY_POSITION = 0;
    public static double NORMAL_POSITION = 1;

    public Command deployRamp(double targetPos) {
        return instant(() -> {
            rampServo1.setPosition(DEPLOY_POSITION);
            rampServo2.setPosition(DEPLOY_POSITION);
        });
    }

    public Command backToNormalPos(double targetPos) {
        return instant(() -> {
            rampServo1.setPosition(NORMAL_POSITION);
            rampServo2.setPosition(NORMAL_POSITION);
        });
    }
}
