package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.firstinspires.ftc.teamcode.lib.command.Command;
import org.firstinspires.ftc.teamcode.lib.command.CommandClock;
import org.firstinspires.ftc.teamcode.lib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.lib.pathing.Alliance;

import java.util.function.BiFunction;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class AimAtCellCommand extends Command {

    private static final double minDist = 1.0;

    private final DriveSubsystem drive;
    private final DoubleSupplier driverForward;
    private final DoubleSupplier driverLeft;
    private final Supplier<Alliance> alliance;

    private BiFunction<Pose2d, Alliance, Translation2d> targetFunction;

    private DoubleSupplier fieldVelocityX = () -> 0.0;
    private DoubleSupplier fieldVelocityY = () -> 0.0;

    private double shooterOffsetRadians = 0.0;
    private double aimRadiusInches = 5.0;
    private double minToleranceRadians = Math.toRadians(1.0);
    private double maxToleranceRadians = Math.toRadians(6.0);
    private double settleSeconds = 0.15;
    private boolean holdUntilInterrupted = false;

    private Translation2d target;
    private double distanceInches = Double.NaN;
    private double headingErrorRadians = Double.NaN;
    private double toleranceRadians = Double.NaN;
    private double inToleranceSinceSeconds = Double.NaN;

    //turn in place
    public AimAtCellCommand(DriveSubsystem drive, Supplier<Alliance> alliance,
                            Supplier<CellPicker.Side> side) {
        this(drive, () -> 0.0, () -> 0.0, alliance, side);
    }


    /* aim while moving
    * driverFwd: forward stick
    * driverLeft: strafe stick
    * alliance: take a wild guess
    * side: which cell to aim at */
    public AimAtCellCommand(DriveSubsystem drive, DoubleSupplier driverForward,
                            DoubleSupplier driverLeft, Supplier<Alliance> alliance,
                            Supplier<CellPicker.Side> side) {
        this.drive = drive;
        this.driverForward = driverForward;
        this.driverLeft = driverLeft;
        this.alliance = alliance;
        this.targetFunction =
                (pose, playing) -> CellPicker.select(playing, side.get(), pose);
        addRequirements(drive);
        withName("AimAtHive");
    }

    //override cell picker
    public AimAtCellCommand withTargetFunction(
            BiFunction<Pose2d, Alliance, Translation2d> function) {
        this.targetFunction = function;
        return this;
    }

    //SOTM
    public AimAtCellCommand withFieldVelocity(DoubleSupplier vx, DoubleSupplier vy) {
        this.fieldVelocityX = vx;
        this.fieldVelocityY = vy;
        return this;
    }

    //angle of shooter relative to forward of bot
    public AimAtCellCommand withShooterOffset(double radians) {
        this.shooterOffsetRadians = radians;
        return this;
    }

    //tolerance of aim
    public AimAtCellCommand withAimRadius(double inches) {
        this.aimRadiusInches = inches;
        return this;
    }

    //clamp tolerance
    public AimAtCellCommand withToleranceRange(double minRadians, double maxRadians) {
        this.minToleranceRadians = minRadians;
        this.maxToleranceRadians = maxRadians;
        return this;
    }

    //time to settle (duh)
    public AimAtCellCommand withSettleTime(double seconds) {
        this.settleSeconds = seconds;
        return this;
    }

    //keep tracking until
    public AimAtCellCommand holdUntilInterrupted() {
        this.holdUntilInterrupted = true;
        return this;
    }

    @Override
    public void initialize() {
//        drive.resetHeadingController();
        headingErrorRadians = Double.NaN;
        inToleranceSinceSeconds = Double.NaN;
    }

    @Override
    public void execute() {
        Alliance playing = alliance.get();
        Pose2d pose = drive.getPose();

        target = targetFunction.apply(pose, playing);

        double dx = target.getX() - pose.getX();
        double dy = target.getY() - pose.getY();
        distanceInches = Math.hypot(dx, dy);

        // Shooter direction in the field is heading + offset. We want that equal to the
        // bearing to the target, so the robot heading we want is bearing - offset.
        // Going through Rotation2d wraps it into (-pi, pi].
        Rotation2d desired = new Rotation2d(Math.atan2(dy, dx) - shooterOffsetRadians);
        headingErrorRadians = desired.minus(pose.getRotation()).getRadians();

        // How fast the bearing is sweeping. The target is fixed, so it moves relative to
        // the robot at -v, and d(bearing)/dt = (dy*vx - dx*vy) / r^2.
        double feedforward = 0.0;
        if (distanceInches > minDist) {
            feedforward = (dy * fieldVelocityX.getAsDouble() - dx * fieldVelocityY.getAsDouble())
                    / (distanceInches * distanceInches);
        }

        toleranceRadians = Math.max(minToleranceRadians, Math.min(maxToleranceRadians,
                Math.atan2(aimRadiusInches, distanceInches)));

        Translation2d fieldVector = new Translation2d(
                driverForward.getAsDouble(), driverLeft.getAsDouble())
                .rotateBy(playing.driverForward());
        drive.driveWithHeadingLock(
                fieldVector.getX(), fieldVector.getY(), desired.getRadians(), feedforward);

        double now = CommandClock.nowSeconds();
        if (Math.abs(headingErrorRadians) <= toleranceRadians) {
            if (Double.isNaN(inToleranceSinceSeconds)) {
                inToleranceSinceSeconds = now;
            }
        } else {
            inToleranceSinceSeconds = Double.NaN;
        }
    }

    @Override
    public boolean isFinished() {
        if (holdUntilInterrupted || Double.isNaN(inToleranceSinceSeconds)) {
            return false;
        }
        return CommandClock.nowSeconds() - inToleranceSinceSeconds >= settleSeconds;
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }

    //within tolerance
    public boolean isAimed() {
        return !Double.isNaN(headingErrorRadians)
                && Math.abs(headingErrorRadians) <= toleranceRadians;
    }

    //get the error
    public double getHeadingErrorRadians() {
        return headingErrorRadians;
    }

    //tolerance for heading
    public double getToleranceRadians() {
        return toleranceRadians;
    }

    //distance to goal
    //TODO: make maps for shooter using this
    public double getDistanceInches() {
        return distanceInches;
    }

    //get the cell position being aimed at
    public Translation2d getTarget() {
        return target;
    }

    //whats going on!
    public String getStatus() {
        if (Double.isNaN(headingErrorRadians)) {
            return "no solution yet";
        }
        if (isAimed()) {
            return String.format("AIMED (%.1f deg off, %.0f in away)",
                    Math.toDegrees(headingErrorRadians), distanceInches);
        }
        return String.format("turning (%.1f deg off, need %.1f)",
                Math.toDegrees(headingErrorRadians), Math.toDegrees(toleranceRadians));
    }
}