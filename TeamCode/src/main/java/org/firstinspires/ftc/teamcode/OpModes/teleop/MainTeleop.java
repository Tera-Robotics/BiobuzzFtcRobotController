package org.firstinspires.ftc.teamcode.OpModes.teleop;

import static dev.nextftc.units.Units.Amperes;

import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Robot;

import dev.nextftc.control.filters.Debouncer;
import dev.nextftc.robot.drive.DriveCommands;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;
import dev.nextftc.telemetry.Telemetry;

@NextTeleop(name = "TeleOp Principal", group = "TeleOp")
public class MainTeleop extends NextOpMode {

    private static final Gamepad.RumbleEffect READY_RUMBLE_EFFECT = new Gamepad.RumbleEffect.Builder()
            .addStep(1.0, 1.0, 160)
            .addStep(0.0, 0.0, 70)
            .addStep(1.0, 1.0, 160)
            .build();

    private final Robot robot;
    private final CommandGamepad driver;
    private VoltageSensor batteryVoltageSensor;

    public MainTeleop(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.driver = new CommandGamepad(gamepad1);

        // Garante todos os NextMotors ativos (caso venha do RedAuto ou ShooterTest)
        robot.restoreAllMotors();

        // Configura o NextPinpoint e a NextLimelight no INIT
        robot.drivetrain.initPinpoint(true);
        robot.limelight.initVision(hardwareMap);
    }

    @Override
    public void start() {
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().hasNext()
                ? hardwareMap.voltageSensor.iterator().next()
                : null;

        // 1. Tração Mecanum Field-Centric usando o heading do NextPinpoint
        robot.drivetrain.driveFieldCentric(
                gamepad1,
                robot.drivetrain::getHeadingRadians
        ).schedule();

        // 2. Slow mode no Left Bumper
        driver.leftBumper()
                .onTrue(Commands.instant(() -> DriveCommands.setScalar(0.4)))
                .onFalse(Commands.instant(() -> DriveCommands.setScalar(0.8)));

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
        //driver.back().onTrue(Commands.instant(robot.drivetrain.pinpoint::resetPosAndIMU));
    }

    @Override
    public void periodic() {
        // Telemetria unificada NextFTC 0.4.0 -> Driver Station + .wpilog + AdvantageScope (NT4)
        Telemetry.log("/Robot/State", robot.getCurrentState().name());
        if (batteryVoltageSensor != null) {
            Telemetry.log("/Robot/BatteryV", batteryVoltageSensor.getVoltage());
        }
        Telemetry.log("/Robot/HeadingDeg", Math.toDegrees(robot.drivetrain.getHeadingRadians()));

        Telemetry.log("/Launcher/State", robot.launcher.getState().name());
        Telemetry.log("/Launcher/TargetRPM", robot.launcher.getTargetRPM());
        Telemetry.log("/Launcher/CurrentRPM", robot.launcher.getCurrentRPM());
        Telemetry.log("/Launcher/Ready", robot.launcher.isReady());

        Telemetry.log("/Collector/M1CurrentA", robot.collector.collectMotor1.getCurrent().into(Amperes));
        Telemetry.log("/Collector/M2CurrentA", robot.collector.collectMotor2.getCurrent().into(Amperes));
        Telemetry.log("/Collector/M1Stalled", robot.collector.isMotor1Stalled());
        Telemetry.log("/Collector/M2Stalled", robot.collector.isMotor2Stalled());
        Telemetry.log("/Collector/M2Loaded", robot.collector.isMotor2Loaded());
        Telemetry.log("/Collector/Full", robot.collector.isFull());
        Telemetry.log("/Collector/Expelling", gamepad1.dpad_down);

        Telemetry.log("/Vision/Connected", robot.limelight.isConnected());
        Telemetry.log("/Vision/Status", robot.limelight.getDiagnosticStatus());
        Telemetry.log("/Vision/Pipeline", robot.limelight.getLastPipelineIndex());
        Telemetry.log("/Vision/HasTarget", robot.limelight.hasLiveTarget());
        Telemetry.log("/Vision/UsingMemory", robot.limelight.isUsingMemoryFallback());
        double distanceM = robot.limelight.getDistanceMeters();
        double rawDistanceM = robot.limelight.getRawDistanceMeters();
        Telemetry.log("/Vision/TagId", robot.limelight.getLastTagId());
        Telemetry.log("/Vision/HiveGroup", robot.limelight.getLastActiveGroup());
        Telemetry.log("/Vision/RawDistanceM", Double.isNaN(rawDistanceM) ? -1.0 : rawDistanceM);
        Telemetry.log("/Vision/DistanceM", Double.isNaN(distanceM) ? -1.0 : distanceM);
        Telemetry.log("/Vision/TxDeg", robot.limelight.getLastTxDeg());
        Telemetry.log("/Vision/TyDeg", robot.limelight.getLastTyDeg());
        Telemetry.log("/Vision/TableRPM", robot.limelight.getTargetRpm());
    }

    @Override
    public void end() {
        gamepad1.stopRumble();
        robot.collector.stopMotorsNow();
        robot.launcher.stop();
        robot.currentState = RobotState.COLLECT;
        robot.drivetrain.disablePinpoint();
        robot.limelight.stopVision();
        DriveCommands.setScalar(1.0);
    }
}