package org.firstinspires.ftc.teamcode.biobuzz.controllers;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlyWheelController {
    private final DcMotor flyWheel;
    private final DcMotor kickerWheel;
    private final Gamepad gamePad;
    //     private CRServo hoodServo;
    private final Telemetry telemetry;
    private static final double FLYWHEEL_MAX_VELOCITY = 1400;
    private static final double MAX_VELOCITY = 2800; // (6000 RPM/60 SEC)*28 TICKS/REV
    private static final double FLYWHEEL_MIN_VELOCITY = 700;
    private static final double FLYWHEEL_DEFAULT_VELOCITY = 1400;
    private double velocity, preVelocity=0, lastNonZeroVelocity;
    public boolean flyWheelStarted = false;
    public boolean kickerWheelStarted = false;
    private double kickerWheelVelocity;
    private boolean isVariableSpeed = false;
    private IntakeControllerWithRamp intakeController;
    private ElapsedTime mixedModeTimer;
    public boolean FlyWheelStarted = true;
    private CRServo rampExitDoor = null;
     private double rampExitDoorClosePower = 0.15;
     private double rampExitDoorOpenPower = -0.5;

    public FlyWheelController(HardwareMap hardwareMap, Gamepad pad,
                              IntakeControllerWithRamp inController, Telemetry tmetry){
        intakeController = inController;

        flyWheel = hardwareMap.get(DcMotor.class, "flyWheelMotor");
        flyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel.setDirection(DcMotor.Direction.FORWARD);
        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        kickerWheel = hardwareMap.get(DcMotor.class, "kickerWheelMotor");
        kickerWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        kickerWheel.setDirection(DcMotor.Direction.REVERSE);
        kickerWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        rampExitDoor = hardwareMap.get(CRServo.class, "rampExitDoorServo");
        closeDoor();

        gamePad = pad;
        telemetry = tmetry;

        velocity = FLYWHEEL_DEFAULT_VELOCITY;
        lastNonZeroVelocity = velocity;

        kickerWheelVelocity = MAX_VELOCITY;

        mixedModeTimer = new ElapsedTime();
    }

    public void setIsVariableSpeed(boolean value){
        isVariableSpeed = value;
    }

    public void run() {
        // Use RC to adjust velocity value at runtime.
        updateFlyWheelVelocity();

        // Set fly wheel velocity.
        runFlyWheel();

        // Set kicker wheel velocity.
        runKickerWheel();

        telemetry.addData("Fly wheel velocity feedback: ", "%.0f ticks/sec", ((DcMotorEx)flyWheel).getVelocity());
        telemetry.addData("Kicker wheel velocity feedback: ", "%.0f ticks/sec", ((DcMotorEx)kickerWheel).getVelocity());
    }

    private void updateFlyWheelVelocity(){
        if(!isVariableSpeed){
            return;
        }
        double vel=lastNonZeroVelocity, step = 25; // ticks/sec
        if (gamePad.xWasPressed()) {
            vel = vel + step;
            vel = Math.min(vel, FLYWHEEL_MAX_VELOCITY);
        }else if(gamePad.yWasPressed()){
            vel = vel - step;
            vel = Math.max(vel, FLYWHEEL_MIN_VELOCITY);
        }
        velocity = vel;
        telemetry.addData("Fly wheel reference velocity: ", "%.0f ticks/sec", velocity);
    }

    private void runFlyWheel(){
        if(gamePad.leftBumperWasPressed() || gamePad.leftTriggerWasPressed()){
            // Toggle behavior
            if(flyWheelStarted){
                velocity = 0;
            }else{
                if(velocity==0) {
                    velocity = lastNonZeroVelocity;
                }
            }
        }else{
            if(flyWheelStarted){
                if(velocity==0) {
                    velocity = lastNonZeroVelocity;
                }
            }else{
                velocity = 0;
            }
        }
        setFlyWheelVelocity(velocity);
    }

    public void setFlyWheelVelocity(double vel){
        if(vel==preVelocity){
            return;
        }
        if(vel==0){ //&& vel!=flyWheel.getPower()){
            flyWheel.setPower(vel);
            flyWheelStarted = false;
        }else{
            ((DcMotorEx) flyWheel).setVelocity(vel);
            flyWheelStarted = true;
        }
        preVelocity = vel;
        if(flyWheelStarted){
            lastNonZeroVelocity = vel;
        }
    }

    private void runKickerWheel(){
        double vel = 0;
        if(gamePad.rightBumperWasPressed() || gamePad.rightTriggerWasPressed()){
            // Toggle behavior
            if(!kickerWheelStarted){
                vel = MAX_VELOCITY;
            }
        }else{
            if(kickerWheelStarted){
                vel = MAX_VELOCITY;
            }
        }

        // Start fly wheel before starting the kicker wheel.
        if(vel>0){
            if(!flyWheelStarted) {
                flyWheelStarted = true;
                runFlyWheel();
                waitms(750);
            }
        }

        if(vel>0){
//            intakeController.collectionMode = false;
//            intakeController.run();
            openDoor();
        }

        setKickerWheelVelocity(vel);

        if(vel==0){
            closeDoor();
//            if(intakeController.shootingMode) {
//                intakeController.shootingMode = false;
//                intakeController.run();
//            }
        }

        // Start intake wheels after starting the kicker wheel.
        if(vel>0){
            if(!intakeController.collectionMode){
                intakeController.collectionMode = true;
                intakeController.run();
            }
//            if(!intakeController.shootingMode) {
//                intakeController.shootingMode = true;
//                intakeController.run();
//            }
            // First push from the intake motor
            waitms(250);

            // Turn off intake motor
            intakeController.collectionMode = false;
            intakeController.run();
            waitms(500);

            // Second push from the intake motor
            intakeController.collectionMode = true;
            intakeController.run();
            waitms(250);

            // Turn off intake motor
            intakeController.collectionMode = false;
            intakeController.run();
            waitms(500);

            // Third push from the intake motor
            intakeController.collectionMode = true;
            intakeController.run();
            waitms(250);
        }

        // Wait and turn off shooter.
        kickerWheelStarted = false;
    }

    private void waitms(long waitTime){
        try{
            Thread.sleep(waitTime);
        }catch(InterruptedException e){
            telemetry.addData("Error: ", e.getMessage());
        }
    }

    public void setKickerWheelVelocity(double vel){
        if(vel==kickerWheelVelocity){
            return;
        }
        if(vel==0){
            kickerWheel.setPower(vel);
            kickerWheelStarted = false;
            flyWheelStarted = false;
        }else{
            ((DcMotorEx) kickerWheel).setVelocity(vel);
            kickerWheelStarted = true;
        }
        kickerWheelVelocity = vel;
    }

    public void startFlyWheel(){
        setFlyWheelVelocity(velocity);
    }

    public void stopFlyWheel(){
        flyWheel.setPower(0);
    }

    public void startKickerWheel(){
        setKickerWheelVelocity(kickerWheelVelocity);
    }

    public void stopKickerWheel(){
        kickerWheel.setPower(0);
    }

    public void start(){
        setFlyWheelVelocity(velocity);
        setKickerWheelVelocity(kickerWheelVelocity);
    }

    public void start(double vel){
        setFlyWheelVelocity(vel);
        setKickerWheelVelocity(kickerWheelVelocity);
    }

    public void stop(){
        flyWheel.setPower(0);
        kickerWheel.setPower(0);
        closeDoor();
        flyWheelStarted = false;
        kickerWheelStarted = false;
    }

    public boolean isNectar(){
        double NECTAR_THRESHOLD = 500;
        return Math.abs(((DcMotorEx)kickerWheel).getVelocity())<NECTAR_THRESHOLD;
    }

     public void openDoor(){
         rampExitDoor.setPower(rampExitDoorOpenPower);
     }

     public void closeDoor(){
         rampExitDoor.setPower(rampExitDoorClosePower);
     }


}
