/*
 * Shoot on the move in autonomous: follow a path while tracking the goal.
 *
 * The path decides where the robot GOES; the aiming solution decides where it
 * FACES. Both at once, which is only possible because heading comes from a
 * HeadingSource -- see AimAtTargetHeading.
 *
 * Works with either aiming mode. AimAtGoalHeading aims at a coordinate from the goal
 * table, which can be a goal the camera cannot currently see -- usually what an
 * autonomous wants. AimAtTargetHeading with a VisionTargetSource aims at whatever
 * the camera is looking at instead, needing no goal coordinates and no reliance on
 * the field pose; there the shot is refused whenever nothing is in frame.
 *
 *   AimAtGoalHeading aim = new AimAtGoalHeading(selector, () -> alliance,
 *           localization::getVisibleTagIds);        // or any AimAtTargetHeading
 *   PathChain chain = new PathChain(
 *           new Path(curve).setHeadingSource(aim)
 *                          .addMarker(PathMarker.atT(0.3, () -> {})));
 *   schedule(new FollowPathAndShootCommand(drive, shooter, chain, aim));
 *
 * The solution is computed once, inside the heading source, and read back here --
 * so the shooter spins up for exactly the shot the robot is aiming.
 */
package org.firstinspires.ftc.teamcode.lib.command.commands;

import org.firstinspires.ftc.teamcode.lib.command.Command;
import org.firstinspires.ftc.teamcode.lib.pathing.Follower;
import org.firstinspires.ftc.teamcode.lib.pathing.PathChain;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystemOld;
import org.firstinspires.ftc.teamcode.subsystems.localization.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimIntakeSubsys;
import org.firstinspires.ftc.teamcode.subsystems.scrimbot.ScrimShooterSubsys;

public class FollowPathCommandSlot extends Command {

    private final DriveSubsystem drive;
    private final ScrimIntakeSubsys intake;
    private final ScrimShooterSubsys shooter;
    private final PathChain chain;
    private final Follower follower;

    public FollowPathCommandSlot(DriveSubsystem drive,
                                 ScrimIntakeSubsys intake,
                                 ScrimShooterSubsys shooter,
                                 PathChain chain) {
        this.drive = drive;
        this.intake = intake;
        this.shooter = shooter;
        this.chain = chain;

        this.follower = new Follower(drive.getLocalization(), drive.getDrivetrain());
        this.follower.setUpdatesLocalizer(false);

        addRequirements(drive);
        withName("FollowPathAndShoot");
    }

    @Override
    public void initialize() {
        follower.followPath(chain);
    }

    @Override
    public void execute() {
        follower.update();
    }

    @Override
    public boolean isFinished() {
        return !follower.isBusy();
    }

    @Override
    public void end(boolean interrupted) {
        follower.stop();
        drive.stop();
    }

    public Follower getFollower() {
        return follower;
    }
}
