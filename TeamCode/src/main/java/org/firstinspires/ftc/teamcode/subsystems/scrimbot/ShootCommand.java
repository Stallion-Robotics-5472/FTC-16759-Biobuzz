package org.firstinspires.ftc.teamcode.subsystems.scrimbot;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lib.command.Command;

import java.util.function.BooleanSupplier;

public class ShootCommand extends Command {
    ScrimIntakeSubsys intake;
    ScrimShooterSubsys shooter;
    double open;
    double closed;
    double target = 0;
    BooleanSupplier requested;
    BooleanSupplier trimDown;
    BooleanSupplier trimUp;
    boolean lastTrimDown = false;
    boolean lastTrimUp = false;
    ElapsedTime timer = new ElapsedTime();
    BooleanSupplier aligned;
    public ShootCommand(ScrimIntakeSubsys intake,
                        ScrimShooterSubsys shooter,
                        double open,
                        double closed,
                        double target,
                        BooleanSupplier requested,
                        BooleanSupplier trimDown,
                        BooleanSupplier trimUp,
                        BooleanSupplier aligned) {
        this.intake = intake;
        this.shooter = shooter;
        this.open = open;
        this.closed = closed;
        this.target = target;
        this.requested = requested;
        this.trimDown = trimDown;
        this.trimUp = trimUp;
        this.aligned = aligned;

        addRequirements(intake, shooter);
        withName("Shoot");
    }

    @Override
    public void initialize() {
        shooter.setTPS(target);
        timer.reset();
    }

    @Override
    public void execute() {
        shooter.setGate(open);
        shooter.setTPS(1130);
        if (timer.milliseconds() > 900) {
            intake.setIntake(1);
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.setGate(closed);
    }

    void trim(){
        if (trimUp.getAsBoolean()) { target += 10; }
        if (trimDown.getAsBoolean()) { target -= 10; }
    }

    public void addTelemetry(Telemetry telemetry){
        telemetry.addData("Aligned", aligned.getAsBoolean());
        telemetry.addData("Spun Up", shooter.getShooter().isReady());
        telemetry.addData("Target", target);
    }

    public double getTarget(){ return target; }
}