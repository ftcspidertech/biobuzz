
package org.firstinspires.ftc.teamcode.biobuzz.navigation;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TeleMecanumRobotController {
    public double kMove = 0.25;
    public double kTurn = 0.125;
    private final MecanumRobotController robot;
    private final Gamepad gamePad;
    private final Telemetry telemetry;

    public TeleMecanumRobotController(HardwareMap hardwareMap, Gamepad pad, Telemetry tmetry) {

        robot = new MecanumRobotController(hardwareMap,tmetry,1.0,1.0);
        gamePad = pad;

        telemetry = tmetry;
    }

    public void run(){
        // Update max speeds
        double rate = 0.01;
        if(gamePad.dpadUpWasPressed()){
            kMove = Math.min(1,kMove+ rate);
        }else if(gamePad.dpadDownWasPressed()){
            kMove = Math.max(0.1,kMove- rate);
        }else if(gamePad.dpadRightWasPressed()){
            kTurn = Math.min(1,kTurn+ rate);
        }else if(gamePad.dpadLeftWasPressed()){
            kTurn = Math.max(0.1,kTurn- rate);
        }
//        telemetry.addData("Navigation","kMove=%f, kTurn=%f",kMove,kTurn);

        // Control robot with joystick.
        float y = -gamePad.left_stick_y;
        float x = gamePad.left_stick_x;
        float rx = gamePad.right_stick_x;
        robot.splitStickArcadeDrive(y*kMove,x*kMove,rx*kTurn);
    }

    public MecanumRobotController getRobotController(){
        return robot;
    }

    public void goForward(double speed, double distanceInInch){
        robot.goForward(speed,distanceInInch);
    }

    public void turnLeft(double speed, double angle){
        robot.turnLeft(speed,angle);
    }

    public void turnRight(double speed, double angle){
        robot.turnRight(speed,angle);
    }

    public void stop(){
        robot.stop();
    }
}
