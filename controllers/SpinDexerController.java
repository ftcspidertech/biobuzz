package org.firstinspires.ftc.teamcode.biobuzz.controllers;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class SpinDexerController {
    private DcMotor spinDexer = null;
    private Gamepad gamePad = null;
    private Telemetry telemetry = null;
    private final double DEFAULT_POWER = 0.25;
    private double power;
    private boolean isVariablePower = false;
//    private boolean isStopped = false;

    public SpinDexerController(HardwareMap hardwareMap, Gamepad pad, Telemetry tmetry){
        gamePad = pad;
        telemetry = tmetry;
        power = DEFAULT_POWER;
        initMotor(hardwareMap);
    }

    private void initMotor(HardwareMap hardwareMap){
        spinDexer = hardwareMap.get(DcMotor.class, "spinDexer");
        spinDexer.setDirection(DcMotorSimple.Direction.FORWARD);
        spinDexer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void run(){
        updatePower();
        setPower(power);
    }

    public double getVelocity(){
        return ((DcMotorEx)spinDexer).getVelocity();
    }

    private void updatePower(){
        if(!isVariablePower){
            return;
        }
        double step = 0.05;
        if (gamePad.xWasPressed()) {
             power += step;
             power = Math.min(power, 1.0);
         }else if(gamePad.yWasPressed()){
             power -= step;
             power = Math.max(power, 0.0);
         }
    }

    public void setIsVariablePower(boolean value){
        isVariablePower = value;
    }

    public void stop(){
        setPower(0);
    }

    public void setPower(double value){
        power = value;
        spinDexer.setPower(power);
//      telemetry.addData("Spindexer:", "power=%1.2f, speed=%.0f ticks/sec", power, getVelocity());
    }

    public void reverseDirection(){
        setPower(-power);
    }

    public void setDefaultPower(){
        setPower(DEFAULT_POWER);
    }
}
