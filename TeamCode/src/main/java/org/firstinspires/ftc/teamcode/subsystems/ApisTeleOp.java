package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.lib.command.Commands;
import org.firstinspires.ftc.teamcode.lib.command.RunCommand;
import org.firstinspires.ftc.teamcode.lib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.lib.util.BatteryMonitor;
import org.firstinspires.ftc.teamcode.pathing.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.localization.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localization;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimIntakeSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ShootCommand;

@TeleOp(name = "ApisTeleOp")
//@Disabled
public class ApisTeleOp extends CommandOpMode {
    ScrimIntakeSubsys intake;
    DriveSubsystem drive;
    private static final Pose2d startPose = new Pose2d(0, 0, new Rotation2d(Math.toRadians(90)));
    private static final double slow = 0.4;
    private BatteryMonitor battery;
    private Alliance alliance = Alliance.RED;
    boolean absolute = false;
    @Override
    public void configure() {
        intake = new ScrimIntakeSubsys(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);
        battery = BatteryMonitor.from(hardwareMap);

        register(intake, drive);

        drive.getLocalization().setStartingPose(startPose);

        setDefaultCommand(drive, new RunCommand(() -> {
            double scale = gamepad1.right_bumper ? slow : 1.0;

            whenPressed(() -> gamepad2.options,
                    Commands.runOnce(() -> drive.resetHeadingController()));

            if (absolute){
                drive.driveDriverRelative(
                        -gamepad1.left_stick_y * scale,
                        -gamepad1.left_stick_x * scale,
                        gamepad1.right_stick_x * scale,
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
            intakeSpeed = gamepad2.left_trigger > 0.5 ? -1.0 : intakeSpeed;
            intake.setIntake(intakeSpeed);
        }, intake).withName("IntakeControl"));
    }

    @Override
    public void onStart() {
    }

    @Override
    public void periodic() {
        battery.update();
        drive.addTelemetry(telemetry);
        telemetry.addData("c", getScheduler().getScheduledCommands());
    }

    /*This is the stop*/
    @Override
    public void onStop(){
        intake.stop();
        drive.stop();
        drive.getLocalization().stop();
    }
}