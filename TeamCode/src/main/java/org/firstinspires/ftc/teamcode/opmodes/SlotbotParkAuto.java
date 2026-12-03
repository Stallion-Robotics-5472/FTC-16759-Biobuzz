package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.lib.command.Commands;
import org.firstinspires.ftc.teamcode.lib.command.RunCommand;
import org.firstinspires.ftc.teamcode.lib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.lib.pathing.BezierCurve;
import org.firstinspires.ftc.teamcode.lib.pathing.Follower;
import org.firstinspires.ftc.teamcode.lib.pathing.Path;
import org.firstinspires.ftc.teamcode.lib.pathing.PathChain;
import org.firstinspires.ftc.teamcode.lib.util.BatteryMonitor;
import org.firstinspires.ftc.teamcode.lib.pathing.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.localization.AimAtCellCommand;
import org.firstinspires.ftc.teamcode.subsystems.localization.CellPicker;
import org.firstinspires.ftc.teamcode.subsystems.localization.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localization;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimIntakeSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimShooterSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ShootCommand;

@Autonomous(name = "Park Auto")
//@Disabled
public class SlotbotParkAuto extends CommandOpMode {
    ScrimIntakeSubsys intake;
    ScrimShooterSubsys shooter;
    DriveSubsystem drive;
    Follower follower;
    Pose2d start = new Pose2d(64.1, 63.3, Rotation2d.fromDegrees(90));
    private BatteryMonitor battery;
    double gateClosed = 0.26;
    double oppaDown = 0;

    @Override
    public void configure() {
        intake = new ScrimIntakeSubsys(hardwareMap);
        shooter = new ScrimShooterSubsys(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);
        battery = BatteryMonitor.from(hardwareMap);
        follower = new Follower(drive.getLocalization(), drive.getDrivetrain());
        drive.getLocalization().setStartingPose(start);

        register(intake, shooter, drive);

        follower.followPath(buildChain());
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
        follower.update();

        if (opModeInInit()) {
            telemetry.addLine();
            telemetry.addLine("Good Luck!");
        }
    }

    /*This is the stop*/
    @Override
    public void onStop() {
        intake.stop();
        shooter.stop();
        drive.stop();
        drive.getLocalization().stop();
    }

    private PathChain buildChain() {
        Path leavePark = new Path(new BezierCurve(
                new Translation2d(64.1, 63.3),
//                new Translation2d(58.1, 55),
                new Translation2d(52.1, 63.3)))
                .setConstantHeading(Math.toRadians(90));
        return new PathChain(leavePark);
    }
}