package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.lib.command.Commands;
import org.firstinspires.ftc.teamcode.lib.command.RunCommand;
import org.firstinspires.ftc.teamcode.lib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.lib.util.BatteryMonitor;
import org.firstinspires.ftc.teamcode.lib.pathing.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.localization.AimAtCellCommand;
import org.firstinspires.ftc.teamcode.subsystems.localization.CellPicker;
import org.firstinspires.ftc.teamcode.subsystems.localization.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimIntakeSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimShooterSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ShootCommand;

@TeleOp(name = "SlotbotTeleop")
//@Disabled
public class SlotbotTeleOp extends CommandOpMode {
    ScrimIntakeSubsys intake;
    ScrimShooterSubsys shooter;
    DriveSubsystem drive;
    private static final double slow = 0.4;
    private BatteryMonitor battery;
    private Alliance alliance = Alliance.RED;
    boolean absolute = true;
    double gateOpen = 0.21;
    double gateClosed = 0.27;
    double oppaDown = 0;
    double oppaUp = 0.5;
    int flowerUp = 50;
    int flowerDown = -100;
    double target = 1120;
    boolean lastY = false;
    boolean lastB = false;
    ShootCommand shootCommand;
    AimAtCellCommand aim;
    CellPicker.Side side = CellPicker.Side.NEAREST;
    @Override
    public void configure() {
        intake = new ScrimIntakeSubsys(hardwareMap);
        shooter = new ScrimShooterSubsys(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);
        battery = BatteryMonitor.from(hardwareMap);

        register(intake, shooter, drive);

        drive.getLocalization().setStartingPose(new Pose2d(52.1, 63.3, Rotation2d.fromDegrees(90)));

        setDefaultCommand(drive, new RunCommand(() -> {
            double scale = gamepad1.right_bumper ? slow : 1.0;

            whenPressed(() -> gamepad1.options,
                    Commands.runOnce(() -> drive.resetHeadingController()));

            if (absolute){
                drive.driveDriverRelative(
                        -gamepad1.left_stick_x * scale,
                        gamepad1.left_stick_y * scale,
                        -gamepad1.right_stick_x * scale,
                    alliance);}
            else {
                drive.driveRobotCentric(
                        gamepad1.left_stick_y * scale,
                        gamepad1.left_stick_x * scale,
                        gamepad1.right_stick_x * scale
                );
            }
        }, drive).withName("DriverControl"));


        setDefaultCommand(intake, new RunCommand(() -> {
            double intakeSpeed = gamepad1.left_trigger > 0.2 ? 1.0 : 0;
            intakeSpeed = gamepad1.left_bumper ? -1.0 : intakeSpeed;
            int flowerPos = gamepad2.y && !lastY ? flowerDown : flowerUp;
//            lastY = gamepad2.y;
            intake.setFlower(flowerPos);
            intake.setIntake(intakeSpeed);
        }, intake).withName("IntakeControl"));


        setDefaultCommand(shooter, new RunCommand(() -> {
            shooter.setOppa(gamepad2.b && !lastB ? oppaUp : oppaDown);
//            lastB = gamepad2.b;
            shooter.setTPS(1000);
        }, shooter).withName("ShooterControl"));

        whenPressed(() -> gamepad2.dpad_up,
                Commands.runOnce(() -> target += 10));
        whenPressed(() -> gamepad2.dpad_down,
                Commands.runOnce(() -> target -= 10));

        shootCommand = new ShootCommand(
                intake,
                shooter,
                gateOpen,
                gateClosed,
                target,
                () -> gamepad1.right_trigger > 0.25,
                () -> gamepad2.dpad_down,
                () -> gamepad2.dpad_up,
                () -> aim.isFinished()
        );
        whileHeld(() -> gamepad1.right_trigger > 0.25, shootCommand);

        aim = new AimAtCellCommand(
                drive,
                () -> gamepad1.left_stick_y * slow,
                () -> gamepad1.left_stick_x * slow,
                () -> alliance,
                () -> side
        ).withShooterOffset(Math.PI);
        whenPressed(() -> gamepad1.right_bumper, aim);
    }

    @Override
    public void onStart() {
        shooter.setGate(gateClosed);
//        intake.setFlower(flowerUp);
        shooter.setOppa(oppaDown);
    }

    @Override
    public void periodic() {
        battery.update();

        if(opModeInInit()){
            whenPressed(() -> gamepad1.b,
                    Commands.runOnce(() -> alliance = Alliance.RED));
            whenPressed(() -> gamepad1.x,
                    Commands.runOnce(() -> alliance = Alliance.BLUE));

            whenPressed(() -> gamepad1.dpad_up && opModeInInit(),
                    Commands.runOnce(() -> absolute = false));
            whenPressed(() -> gamepad1.dpad_down && opModeInInit(),
                    Commands.runOnce(() -> absolute = true));

            drive.getLocalization().setStartingPose(new Pose2d(52.1, 63.3, Rotation2d.fromDegrees(90)));


            telemetry.addLine("Select the Alliance: B for Red, X for Blue");
            telemetry.addData("Alliance", alliance);
            telemetry.addLine();
            telemetry.addLine("Select the Drive Mode");
            telemetry.addData("Drive", absolute ? "Field-Centric" : "Robot-Centric");
            telemetry.addLine();
            telemetry.addLine("Good Luck!");
        }

        shooter.addTelemetry(telemetry);
        drive.addTelemetry(telemetry);
        telemetry.addData("c", getScheduler().getScheduledCommands());
        telemetry.addData("target", aim.getTarget());
    }

    /*This is the stop*/
    @Override
    public void onStop(){
        intake.stop();
        shooter.stop();
        drive.stop();
        drive.getLocalization().stop();
    }
}
