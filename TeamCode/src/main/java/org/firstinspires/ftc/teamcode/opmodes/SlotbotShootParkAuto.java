package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.lib.command.Commands;
import org.firstinspires.ftc.teamcode.lib.command.commands.FollowPathCommandSlot;
import org.firstinspires.ftc.teamcode.lib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.lib.pathing.BezierCurve;
import org.firstinspires.ftc.teamcode.lib.pathing.Follower;
import org.firstinspires.ftc.teamcode.lib.pathing.Path;
import org.firstinspires.ftc.teamcode.lib.pathing.PathChain;
import org.firstinspires.ftc.teamcode.lib.pathing.PathMarker;
import org.firstinspires.ftc.teamcode.lib.util.BatteryMonitor;
import org.firstinspires.ftc.teamcode.subsystems.localization.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimIntakeSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimShooterSubsys;
import org.opencv.core.Mat;

@Autonomous(name = "Park Shoot Auto")
//@Disabled
public class SlotbotShootParkAuto extends CommandOpMode {
    ScrimIntakeSubsys intake;
    ScrimShooterSubsys shooter;
    DriveSubsystem drive;
    Follower follower;
    private BatteryMonitor battery;
    double gateOpen = 0.21;
    double gateClosed = 0.26;
    double oppaDown = 0;
    double oppaUp = 0.5;
    int flowerUp = 0;
    int flowerDown = 0;
    int target = 1120;
    Pose2d start = new Pose2d(-63.3, 16.25, Rotation2d.fromDegrees(180));
    FollowPathCommandSlot followPath;

    @Override
    public void configure() {
        intake = new ScrimIntakeSubsys(hardwareMap);
        shooter = new ScrimShooterSubsys(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);
        battery = BatteryMonitor.from(hardwareMap);
        follower = new Follower(drive.getLocalization(), drive.getDrivetrain());
        drive.getLocalization().setStartingPose(start);

        register(intake, shooter, drive);
    }

    @Override
    public void onStart() {
        shooter.setGate(gateClosed);
        shooter.setOppa(oppaDown);
        intake.setIntake(0);
        intake.setFlower(flowerUp);
        schedule(Commands.sequence(
                Commands.runOnce(() -> shooter.setTPS(target), shooter),
//                new FollowPathCommandSlot(drive, intake, shooter, lineUp()),
                Commands.waitSeconds(1),
                Commands.runOnce(() -> shooter.setGate(gateOpen)),
                Commands.waitSeconds(1),
                Commands.runOnce(() -> intake.setIntake(1)),
                Commands.waitSeconds(1),
                Commands.runOnce(() -> intake.setIntake(0)),
                Commands.runOnce(() -> shooter.setGate(gateClosed)),
//                Commands.runOnce(() -> shooter.setTPS(1000), shooter),
                new FollowPathCommandSlot(drive, intake, shooter, driveToGarden()),
                Commands.waitSeconds(0.5),
                new FollowPathCommandSlot(drive, intake, shooter, collectGarden()),
                Commands.waitSeconds(0.5),
                new FollowPathCommandSlot(drive, intake, shooter, lineUpFromGarden()),
                Commands.runOnce(() -> intake.setIntake(0)),
                Commands.runOnce(() -> shooter.setGate(gateOpen)),
                Commands.waitSeconds(1),
                Commands.runOnce(() -> intake.setIntake(1)),
                Commands.waitSeconds(2),
                Commands.runOnce(() -> intake.setIntake(0)),
                Commands.runOnce(() -> shooter.setGate(gateClosed)),
//                Commands.runOnce(() -> shooter.setTPS(0), shooter),
                new FollowPathCommandSlot(drive, intake, shooter, parkSetup())
        ));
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
        telemetry.addData("Path", "%d  t=%.2f  remaining=%.1f",
                follower.getPathIndex(), follower.getClosestT(), follower.getRemainingLength());
        telemetry.addData("Errors", "cross %.2f  heading %.1f deg",
                follower.getCrossTrackError(), Math.toDegrees(follower.getHeadingError()));
    }

    /*This is the stop*/
    @Override
    public void onStop() {
        intake.stop();
        shooter.stop();
        drive.stop();
        drive.getLocalization().stop();
    }

    private PathChain driveToGarden() {
        Path driveToGarden = new Path(new BezierCurve(
                new Translation2d(-63.3, 16.25),
                new Translation2d(-55, 16.25),
                new Translation2d(-55,60),
                new Translation2d(-55,58),
                new Translation2d(-55,60),
                new Translation2d(-55,62.5)))
                .setConstantHeading(Math.toRadians(180))
                .addMarker(PathMarker.atT(0.3,
                        () -> intake.setIntake(1)));
        return new PathChain(driveToGarden);
    }

    private PathChain collectGarden(){
        Path collectGarden = new Path(new BezierCurve(
                new Translation2d(-55,62.5),
                new Translation2d(-64,62.5),
                new Translation2d(-50,62.5),
                new Translation2d(-64,62.5),
                new Translation2d(-60,60)))
                .setConstantHeading(Math.toRadians(180))
                .addMarker(PathMarker.atT(0.5,
                        () -> shooter.setGate(gateClosed)));
        return new PathChain(collectGarden);
    }

    private PathChain lineUpFromGarden(){
        Path readyUp = new Path(new BezierCurve(
                new Translation2d(-60,60),
                new Translation2d(-63,60),
                new Translation2d(-63.1, 45),
                new Translation2d(-63.2,30),
                new Translation2d(-63.3, 15),
                new Translation2d(-63.3,16.25)))
                .setConstantHeading(Math.toRadians(180));
        return new PathChain(readyUp);
    }

    private PathChain parkSetup() {
//        Path leaveShoot = new Path(new BezierCurve(
//                new Translation2d(-63.3,16.25),
//                new Translation2d(-55,16.25)))
//                .setConstantHeading(Math.toRadians(180));
        Path driveToPark = new Path(new BezierCurve(
                new Translation2d(-63.3,16.25),
                new Translation2d(-55,52),
                new Translation2d(20, 52)))
                .setLinearHeading(Math.toRadians(180), Math.toRadians(90));
        Path park = new Path(new BezierCurve(
                new Translation2d(20,52),
                new Translation2d(20, 58),
                new Translation2d(20,56),
                new Translation2d(20,58)))
                .setConstantHeading(Math.toRadians(90));
        return new PathChain(driveToPark, park);
    }
}