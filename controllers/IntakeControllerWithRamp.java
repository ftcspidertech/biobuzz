package org.firstinspires.ftc.teamcode.biobuzz.controllers;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeControllerWithRamp {

    private DcMotorEx intakeMotor;
    private Gamepad gamepad;
    private Telemetry telemetry;
    private boolean isRunning = false;
    private boolean isIntakeMode = true;
    private ElapsedTime stallTimer =  new ElapsedTime();
    private final double MIN_WAIT = 0.5; // seconds
    private boolean isVariableSpeed = false;
    private double speed;
    private static final double DEFAULT_SPEED = 1150;
    private final double MAX_VELOCITY = 2800;
    private final double MIN_VELOCITY = 25; // 250 ticks
    private double preVelocity = 0;
    private boolean isFull = false;
    private ElapsedTime pushTimer, pushIntervalTimer;
    public boolean collectionMode;
    public boolean shootingMode = false;

    public IntakeControllerWithRamp(HardwareMap hardwareMap, Gamepad pad, Telemetry tmetry){
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        gamepad = pad;
        telemetry = tmetry;
        collectionMode = false;
        pushTimer = new ElapsedTime();
        pushIntervalTimer = new ElapsedTime();

        speed = DEFAULT_SPEED;
    }

    public void run(){
        updateSpeed();
        if (gamepad.startWasPressed()) {
            // Toggle mode
            collectionMode = true;
            if(isRunning){
                if(isIntakeMode){ // forward direction
                    stop();
                    collectionMode = false;
                }else{ // reverse direction
                    stop();
                    setSpeed(speed); // Set forward direction
                }
            }else{
                setSpeed(speed); // forward direction
            }
            isIntakeMode = true;
        }else if(gamepad.backWasPressed()){
            collectionMode = true;
            if(isRunning){
                if(isIntakeMode){ // forward direction
                    stop();
                    setSpeed(-speed); // reverse direction
                }else{
                    stop();
                    collectionMode = false;
                }
            }else{
                setSpeed(-speed); // reverse direction
            }
            isIntakeMode = false;
        }
        else {
            if(collectionMode){
                if(isIntakeMode) {
                    //telemetry.addLine("No button->Collection mode->Intake mode true");
                    setSpeed(speed);
                }else{
                    setSpeed(-speed);
                    //telemetry.addLine("No button->Collection mode->Intake mode false");
                }
            }else{
                stop();
            }        //telemetry.addData("isRunning=",isRunning);

        }

        // Check trapped cases, when intake/spin indexer motor may stall.
        checkIfFull();
        if(isFull){
            collectionMode = false;
        }

        telemetry.addData("Intake motor velocity=","%.0f ticks/sec", ((DcMotorEx)intakeMotor).getVelocity());
        //telemetry.addData("collection mode=",collectionMode);
        //telemetry.addData("isFull=",isFull);
    }


    public void setIsVariableSpeed(boolean value){
        isVariableSpeed = value;
    }

    public void updateSpeed(){
        if(!isVariableSpeed){
            return;
        }
        double step = 50; // ticks
        if (gamepad.aWasPressed()) {
            speed += step;
            speed = Math.min(speed, MAX_VELOCITY);
        }else if(gamepad.bWasPressed()){
            speed -= step;
            speed = Math.max(speed, MIN_VELOCITY);
        }
        //telemetry.addData("Intake speed value = ", speed);
    }

    public void setSpeed(double velocity){
        if(velocity==preVelocity && !shootingMode){
            return;
        }

        if(shootingMode){
            ((DcMotorEx)intakeMotor).setVelocity(MAX_VELOCITY);
        }else{
            ((DcMotorEx)intakeMotor).setVelocity(velocity);
            preVelocity = velocity;

            if(!isRunning) {
                isRunning = true;
            }
            stallTimer.reset();
        }

    }

    public void checkIfFull(){
        isFull = false;

        if (stallTimer.seconds()<MIN_WAIT){
            return;
        }

       double intakeVelocity = Math.abs(((DcMotorEx)intakeMotor).getVelocity());

       if (intakeVelocity<MIN_VELOCITY){
           isFull = true;
       }
    }

    public void start(){
        if(isIntakeMode){
            setSpeed(speed);
        }else{
            setSpeed(-speed);

        }
    }

    public void stop(){
        intakeMotor.setPower(0.0);
        isRunning = false;
        preVelocity = 0;
    }

    private void waitms(long waitTime){
        try{
            Thread.sleep(waitTime);
        }catch(InterruptedException e){
            telemetry.addData("Error: ", e.getMessage());
        }
    }
}
