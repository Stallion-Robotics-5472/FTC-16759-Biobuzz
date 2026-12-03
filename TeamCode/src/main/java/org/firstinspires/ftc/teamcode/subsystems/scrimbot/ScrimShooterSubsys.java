package org.firstinspires.ftc.teamcode.subsystems.scrimbot;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.lib.util.Flywheel;

public class ScrimShooterSubsys extends SubsystemBase {
    Flywheel shooter;
    Servo gate;
    Servo oppa;
    Servo oppaFollower;

    public ScrimShooterSubsys(HardwareMap hardwareMap){
        shooter = new Flywheel(hardwareMap,
                "shooter",
                250,
                0.24,
                20,
                200,
                false);
        gate = hardwareMap.get(Servo.class, "gate");
        oppa = hardwareMap.get(Servo.class, "oppa");
        oppaFollower = hardwareMap.get(Servo.class, "oppaFollower");
        oppaFollower.setDirection(Servo.Direction.REVERSE);
    }

    @Override
    public void periodic() {
    }

    public void setTPS(double TPS){ shooter.setTPS(TPS); }
    public void setGate(double pos){ gate.setPosition(pos); }
    public void setOppa(double pos){ oppa.setPosition(pos); oppaFollower.setPosition(pos); }
    public Servo getGate(){ return gate; }
    public Flywheel getShooter(){ return shooter; }
    public void addTelemetry(Telemetry telemetry){
            shooter.addTelemetry(telemetry);
    }
    public void stop() { shooter.setTPS(0); }
}
