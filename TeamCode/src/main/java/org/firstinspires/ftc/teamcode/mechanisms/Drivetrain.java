
package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.function.Supplier;

import dev.nextftc.control.drive.DriveInput;
import dev.nextftc.control.drive.MecanumKinematics;
import dev.nextftc.control.drive.MecanumWheelPowers;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.sensors.NextPinpoint;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.drive.DriveCommands;


public class Drivetrain implements Mechanism {

    public final NextMotor rightFront = new NextMotor("rightFront");
    public final NextMotor rightBack = new NextMotor("rightBack");
    public final NextMotor leftFront = new NextMotor("leftFront");
    public final NextMotor leftBack = new NextMotor("leftBack");

    public final NextPinpoint pinpoint = new NextPinpoint("pinpoint");

    private final MecanumKinematics kinematics = new MecanumKinematics();
    private boolean pinpointEnabled = false;

    public Drivetrain() {
        rightFront.setDirection(NextMotor.Direction.REVERSE);
        leftFront.setDirection(NextMotor.Direction.REVERSE);
        leftBack.setDirection(NextMotor.Direction.FORWARD);
        rightBack.setDirection(NextMotor.Direction.REVERSE);

        setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setZeroPowerBehavior(NextMotor.ZeroPowerBehavior behavior) {
        leftFront.setZeroPowerBehavior(behavior);
        rightFront.setZeroPowerBehavior(behavior);
        leftBack.setZeroPowerBehavior(behavior);
        rightBack.setZeroPowerBehavior(behavior);
    }

    /**
     * Configura o NextPinpoint usando os mesmos offsets/direções já calibrados no Constants.
     * Deve ser chamado no INIT do OpMode que for usar o Pinpoint.
     */
    public void initPinpoint(boolean resetPoseAndImu) {
        GoBildaPinpointDriver dev = pinpoint.getDevice();
        dev.setOffsets(
                Constants.localizerConfig.xPodOffset.get(),
                Constants.localizerConfig.yPodOffset.get(),
                Constants.localizerConfig.offsetUnits.get()
        );
        dev.setEncoderResolution(Constants.localizerConfig.podType.get());
        dev.setEncoderDirections(
                Constants.localizerConfig.xPodDirection.get(),
                Constants.localizerConfig.yPodDirection.get()
        );
        if (resetPoseAndImu) {
            pinpoint.resetPosAndIMU();
        } else {
            dev.recalibrateIMU();
        }
        pinpointEnabled = true;
    }

    public void disablePinpoint() {
        pinpointEnabled = false;
    }

    public double getHeadingRadians() {
        return pinpoint.getDevice().getHeading(AngleUnit.RADIANS);
    }

    @Override
    public void periodic() {
        if (pinpointEnabled) {
            pinpoint.update();
        }
    }

    // 1. Modo SEM orientação à arena (Robot-Centric)
    public Command driveRobotCentric(Gamepad gamepad) {
        Command drive = DriveCommands.mecanumDrive(
                leftFront,
                rightFront,
                leftBack,
                rightBack,
                gamepad
        );
        return Command.build()
                .setStart(drive::start)
                .setExecute(drive::execute)
                .setDone(drive::done)
                .setEnd(drive::end)
                .requiring(this);
    }

    // 2. Modo COM orientação à arena (Field-Centric) sem o bug de eixos trocados da 0.4.0
    public Command driveFieldCentric(Gamepad gamepad, Supplier<Double> headingRadiansSupplier) {
        return Commands.infinite(() -> {
            double scalar = DriveCommands.getScalar();
            double fx = -gamepad.left_stick_y;
            double fy = gamepad.left_stick_x;
            double h = headingRadiansSupplier.get();
            double cosH = Math.cos(h);
            double sinH = Math.sin(h);

            MecanumWheelPowers powers = kinematics.calculate(
                    new DriveInput(
                            (fx * cosH - fy * sinH) * scalar,
                            (fx * sinH + fy * cosH) * scalar,
                            gamepad.right_stick_x * scalar
                    )
            );
            leftFront.setThrottle(powers.getFrontLeft());
            rightFront.setThrottle(powers.getFrontRight());
            leftBack.setThrottle(powers.getBackLeft());
            rightBack.setThrottle(powers.getBackRight());
        }).requiring(this);
    }
}
