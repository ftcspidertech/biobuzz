package org.firstinspires.ftc.teamcode.biobuzz.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.biobuzz.controllers.IntakeController;


@TeleOp(name = "Motor Test")
public class TestMotor extends OpMode {

    private IntakeController controller = null;
    private DcMotor motor = null;
    private double velocity = 100;
    private double MAX_VELOCITY = 2800;
    private double MIN_VELOCITY = 1000;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotor.class, "flyWheelMotor");
        config();
//        controller = new IntakeController(hardwareMap, gamepad1, telemetry);
//        controller.setIsVariableSpeed(true);
    }

    private void config(){
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
//        controller.run();
        updateFlyWheelVelocity();
    }

    private void updateFlyWheelVelocity(){
        double vel=velocity, step = 25; // ticks/sec
        if(gamepad1.xWasPressed()) {
            vel = vel + step;
        }else if(gamepad1.yWasPressed()){
            vel = vel - step;
        }
        vel = Math.min(vel, MAX_VELOCITY);
        vel = Math.max(vel, MIN_VELOCITY);
        velocity = vel;
        motor.setPower(1.0);
//        ((DcMotorEx)motor).setVelocity(velocity);
//        telemetry.addData("Fly wheel reference velocity: ", "%.0f ticks/sec", velocity);
        telemetry.addData("Fly wheel velocity feedback: ", "%.0f ticks/sec", ((DcMotorEx)motor).getVelocity());
    }

    @Override
    public void stop() {
//        controller.stop();
        motor.setPower(0);
    }

}
