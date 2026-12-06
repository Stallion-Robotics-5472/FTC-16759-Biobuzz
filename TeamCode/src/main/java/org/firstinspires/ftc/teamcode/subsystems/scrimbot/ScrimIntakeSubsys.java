package org.firstinspires.ftc.teamcode.subsystems.scrimbot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lib.command.SubsystemBase;

public class ScrimIntakeSubsys extends SubsystemBase {
    DcMotor intake;
    DcMotorEx flower;
    public ScrimIntakeSubsys(HardwareMap hardwareMap){
        intake = hardwareMap.get(DcMotor.class, "intake");
        flower = hardwareMap.get(DcMotorEx.class, "flower");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        flower.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flower.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(21,0,0,50));
        flower.setTargetPositionTolerance(5);
    }

    @Override
    public void periodic() {

    }
    public void setIntake(double power){ intake.setPower(power); }
    public void setFlower(int target){
        flower.setTargetPosition(target);
        flower.setVelocity(1000);
        flower.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }
    public void addTelemetry(Telemetry telemetry){}
    public DcMotor getIntake() { return intake; }
    public void stop() { intake.setPower(0); }
}
