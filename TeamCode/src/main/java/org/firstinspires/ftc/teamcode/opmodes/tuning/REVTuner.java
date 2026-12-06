package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.lib.pathing.HeadingSource;

@TeleOp(name="REV Motor Tuner")
public class REVTuner extends LinearOpMode {
    DcMotorEx motor;
    int target = 0;
    int down = -125;

    @Override
    public void runOpMode() throws InterruptedException {
        motor = hardwareMap.get(DcMotorEx.class, "motor");
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(20,0,0,0));
//        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed()) { target += 10; setPosition(target); }
            if (gamepad1.dpadDownWasPressed()) { target -= 10; setPosition(target); }
            if (gamepad1.right_bumper){setPosition(down);}
            if (gamepad1.left_bumper){setPosition(target);}
//            motor.setVelocity(1000);

            telemetry.addData("target", target);
            telemetry.addData("pos", motor.getCurrentPosition());
            telemetry.update();
            }
        }
    void setPosition(int target){
        motor.setTargetPosition(target);
        motor.setVelocity(1000);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }
}
