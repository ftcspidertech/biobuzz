package org.firstinspires.ftc.teamcode.biobuzz.controllers;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;

public class PollenFlyWheelController {
    private final DcMotor flyWheel;
    private final DcMotor kickerWheel;
    private final Gamepad gamePad;
    //     private CRServo hoodServo;
    private final Telemetry telemetry;
    private static final double MAX_VELOCITY = 2800; // (6000 RPM/60 SEC)*28 TICKS/REV
    private static final double MIN_VELOCITY = 1000;
    private static final double DEFAULT_VELOCITY = 1400;
    private double velocity, preVelocity=0;
    private boolean flyWheelStarted = false;
    private boolean isVariablePower = false;

    public PollenFlyWheelController(HardwareMap hardwareMap, Gamepad pad, Telemetry tmetry){
        flyWheel = hardwareMap.get(DcMotor.class, "pollenShooter");
        flyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel.setDirection(DcMotor.Direction.FORWARD);
        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        kickerWheel = hardwareMap.get(DcMotor.class, "nectarShooter");
        kickerWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        kickerWheel.setDirection(DcMotor.Direction.FORWARD);
        kickerWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//         hoodServo = hardwareMap.get(CRServo.class, "hoodServo");

        gamePad = pad;
        telemetry = tmetry;

        velocity = MAX_VELOCITY;//DEFAULT_VELOCITY;
    }

    public void setIsVariablePower(boolean value){
        isVariablePower = value;
    }

    public void run() {
        updateVelocity();
        if(gamePad.rightBumperWasPressed() || gamePad.rightTriggerWasPressed()){
            if(flyWheelStarted){
                velocity = 0;
            }
        }
        setVelocity(velocity);
        if(flyWheelStarted) {
            telemetry.addData("Pollen fly wheel velocity: ", "%.0f ticks/sec", velocity);
        }
    }

    private void updateVelocity(){
        if(!isVariablePower){
            return;
        }
        double vel=velocity, step = 25; // ticks/sec
        if (gamePad.xWasPressed()) {
            vel += step;
            vel = Math.min(vel, MAX_VELOCITY);
        }else if(gamePad.yWasPressed()){
            vel -= step;
            vel = Math.max(vel, MIN_VELOCITY);
        }
        velocity = vel;
    }

    public void setVelocity(double vel){
        if(vel==preVelocity){
            return;
        }
        ((DcMotorEx) flyWheel).setVelocity(vel);
        ((DcMotorEx) kickerWheel).setVelocity(vel);
        flyWheelStarted = Math.abs(vel)>0;
        preVelocity = vel;
    }

    public void start(){
        setVelocity(DEFAULT_VELOCITY);
    }

    public void start(double vel){
        setVelocity(vel);
    }

    public void stop(){
        flyWheel.setPower(0);
        kickerWheel.setPower(0);
        flyWheelStarted = false;
    }

}
