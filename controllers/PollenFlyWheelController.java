package org.firstinspires.ftc.teamcode.biobuzz.controllers;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

public class PollenFlyWheelController {
    private final DcMotor flyWheel;
    private final DcMotor kickerWheel;
    private final Gamepad gamePad;
    //     private CRServo hoodServo;
    private final Telemetry telemetry;
    private static final double MAX_VELOCITY = 2800; // (6000 RPM/60 SEC)*28 TICKS/REV
    private static final double MIN_VELOCITY = 1000;
    private static final double DEFAULT_VELOCITY = 1375;
    private double velocity, preVelocity=0, lastNonZeroVelocity;
    private boolean flyWheelStarted = false;
    private boolean kickerWheelStarted = false;
    private double kickerWheelVelocity = 0;
    private boolean isVariablePower = false;
    private IntakeController intakeController;
    private ElapsedTime mixedModeTimer;

    public PollenFlyWheelController(HardwareMap hardwareMap, Gamepad pad,
                                    IntakeController inController, Telemetry tmetry){
        intakeController = inController;

        flyWheel = hardwareMap.get(DcMotor.class, "flyWheelMotor");
        flyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel.setDirection(DcMotor.Direction.FORWARD);
        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        kickerWheel = hardwareMap.get(DcMotor.class, "kickerWheelMotor");
        kickerWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        kickerWheel.setDirection(DcMotor.Direction.FORWARD);
        kickerWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

//         hoodServo = hardwareMap.get(CRServo.class, "hoodServo");

        gamePad = pad;
        telemetry = tmetry;

        velocity = DEFAULT_VELOCITY;
        lastNonZeroVelocity = velocity;

        mixedModeTimer = new ElapsedTime();
    }

    public void setIsVariablePower(boolean value){
        isVariablePower = value;
    }

    public void run() {
        updateFlyWheelVelocity();

        if(gamePad.aWasPressed() || gamePad.rightBumperWasPressed() ||
                gamePad.rightTriggerWasPressed()){
            if(kickerWheelStarted){
                kickerWheelVelocity = 0;
                kickerWheelStarted = false;
            }else{
                if(intakeController.getPower()!=0){
                    intakeController.collectionMode = false;
                }else{
                    if(intakeController.stoppedForStall){
                        mixedModeTimer.reset();
                    }
                }
                kickerWheelVelocity = MAX_VELOCITY;
                kickerWheelStarted = true;
            }
        }else{
            if(kickerWheelStarted){
                if(intakeController.getPower()!=0){
                    if(!intakeController.mixedMode){
                        kickerWheelVelocity = 0;
                        kickerWheelStarted = false;
                    }
                }else{
                    kickerWheelVelocity = MAX_VELOCITY;
                    if(intakeController.stoppedForStall && mixedModeTimer.seconds()>1){
                        intakeController.mixedMode = true;
                        intakeController.stoppedForStall = false;
                    }
                }
            }else{
                kickerWheelVelocity = 0;
            }
        }

        if(kickerWheelVelocity>0) {
            ((DcMotorEx) kickerWheel).setVelocity(kickerWheelVelocity);
        }else{
            kickerWheel.setPower(0);
        }

//        if(flyWheelStarted) {
//            telemetry.addData("Pollen fly wheel velocity: ", "%.0f ticks/sec", velocity);
//        }
    }

    private void updateFlyWheelVelocity(){
        double vel=velocity, step = 25; // ticks/sec
        if (gamePad.xWasPressed()) {
            vel += step;
            vel = Math.min(vel, MAX_VELOCITY);
        }else if(gamePad.yWasPressed()){
            vel -= step;
            vel = Math.max(vel, MIN_VELOCITY);
        }
        velocity = vel;
        ((DcMotorEx)flyWheel).setVelocity(velocity);
        telemetry.addData("Pollen fly wheel velocity: ", "%.0f ticks/sec", velocity);
    }

    public void setVelocity(double vel){
        if(vel==preVelocity){
            return;
        }
        if(vel!=0){
            ((DcMotorEx) flyWheel).setVelocity(vel);
        }else{
            ((DcMotorEx) flyWheel).setVelocity(lastNonZeroVelocity);
        }
        if(vel==0){
            ((DcMotorEx) kickerWheel).setVelocity(vel);
        }else{
            if(vel>=0){
                ((DcMotorEx) kickerWheel).setVelocity(MAX_VELOCITY);
            }else{
                ((DcMotorEx) kickerWheel).setVelocity(-MAX_VELOCITY);
            }
        }
        flyWheelStarted = Math.abs(vel)>0;
        preVelocity = vel;
        if(flyWheelStarted){
            lastNonZeroVelocity = vel;
        }
    }

    public void startKickerWheel(){
        ((DcMotorEx) kickerWheel).setVelocity(MAX_VELOCITY);
    }

    public void stopKickerWheel(){
        kickerWheel.setPower(0);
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
        kickerWheelStarted = false;
    }

}
