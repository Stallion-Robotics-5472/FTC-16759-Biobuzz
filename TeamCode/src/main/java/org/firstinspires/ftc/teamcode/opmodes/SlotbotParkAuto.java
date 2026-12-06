package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.lib.command.Commands;
import org.firstinspires.ftc.teamcode.lib.command.commands.FollowPathCommandSlot;
import org.firstinspires.ftc.teamcode.lib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.lib.pathing.BezierCurve;
import org.firstinspires.ftc.teamcode.lib.pathing.Path;
import org.firstinspires.ftc.teamcode.lib.pathing.PathChain;
import org.firstinspires.ftc.teamcode.lib.util.BatteryMonitor;
import org.firstinspires.ftc.teamcode.subsystems.localization.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimIntakeSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimShooterSubsys;

@Autonomous(name = "Park Auto")
//@Disabled
public class SlotbotParkAuto extends CommandOpMode {
    ScrimIntakeSubsys intake;
    ScrimShooterSubsys shooter;
    DriveSubsystem drive;
    Pose2d start = new Pose2d(64.1, 63.3, Rotation2d.fromDegrees(90));
    private BatteryMonitor battery;
    double gateClosed = 0.26;
    double oppaDown = 0;
    FollowPathCommandSlot followPath;

    @Override
    public void configure() {
        intake = new ScrimIntakeSubsys(hardwareMap);
        shooter = new ScrimShooterSubsys(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);
        battery = BatteryMonitor.from(hardwareMap);
        drive.getLocalization().setStartingPose(start);

        register(intake, shooter, drive);
    }

    @Override
    public void onStart() {
        shooter.setGate(gateClosed);
//        intake.setFlower(flowerUp);
        shooter.setOppa(oppaDown);
        drive.getLocalization().setStartingPose(start);
        schedule(Commands.sequence(
                new FollowPathCommandSlot(drive, intake, shooter, buildChain())));
//                Commands.waitSeconds(3),
//                Commands.runOnce(() -> intake.setIntake(1), intake),
//                Commands.waitSeconds(1)));
    }

    @Override
    public void periodic() {
        battery.update();

        if (opModeInInit()){
            drive.getLocalization().setStartingPose(start);
        }

        Pose2d pose = drive.getLocalization().getPose();
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg",
                pose.getX(), pose.getY(), pose.getRotation().getDegrees());
//        telemetry.addData("Path", "%d  t=%.2f  remaining=%.1f",
//                followPath.getFollower().getPathIndex(), followPath.getFollower().getClosestT(), followPath.getFollower().getRemainingLength());
//        telemetry.addData("Errors", "cross %.2f  heading %.1f deg",
//                followPath.getFollower().getCrossTrackError(), Math.toDegrees(followPath.getFollower().getHeadingError()));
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
                new Translation2d(58.1, 60),
                new Translation2d(52.1, 63.3)))
                .setConstantHeading(Math.toRadians(90));
        return new PathChain(leavePark);
    }
}