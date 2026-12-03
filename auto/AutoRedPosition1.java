package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.navigation.DrivetrainKinematics;
import org.firstinspires.ftc.teamcode.biobuzz.navigation.MecanumRobotController;
import org.firstinspires.ftc.teamcode.biobuzz.navigation.TeleMecanumRobotController;

@Autonomous(name = "Auto Red Position 1")
//@TeleOp(name = "BioBuzz Tele Robot")
public class AutoRedPosition1 extends OpMode{
     private MecanumRobotController robotController = null;
     private ElapsedTime autoLauncherTimer = new ElapsedTime();
     private double movePower = 0.075;
     private boolean task1Complete = false;

//     DcMotor intakeMotor = null;
     private TeleMecanumRobotController teleRobot = null;
     private DrivetrainKinematics kinematics = null;
     private Pose2d robotPose = null;
     DcMotor pollenShooter = null;
     DcMotor nectarShooter = null;

    @Override
    public void init() {
         initControllers();
     }
 
     private void initControllers(){
         robotController = new MecanumRobotController(hardwareMap,telemetry);
         //robotController.tickTolerance = 0;
     }
     @Override
     public void loop() {
         telemetry.addData("Running ", "test loop");
         taskLoop();
         telemetry.update();
     }
     
     @Override
     public void stop() {
         robotController.stop();
     }
     
     private void waitms(long ms){
        try{
            Thread.sleep(ms);
        } catch (Exception e) {
            telemetry.addLine(e.getMessage());
        }
     }
    
     private void taskLoop(){
         telemetry.addLine("Inside task loop:");
         if(!task1Complete) {

/*
             robotController.goForward(movePower,1250,TimeUnit.MILLISECONDS);
             wait(1000);
             robotController.goBackward(movePower,1250,TimeUnit.MILLISECONDS);
             wait(1000);
*/

/*
             robotController.goForward(movePower,12,DistanceUnit.INCH);
             wait(1000);
             robotController.goBackward(movePower,12,DistanceUnit.INCH);
             wait(1000);
*/

/*
             robotController.slideTopRight(movePower,1250,TimeUnit.MILLISECONDS);
             wait(1000);
             robotController.slideBottomLeft(movePower,1250,TimeUnit.MILLISECONDS);
             wait(1000);

             robotController.slideTopLeft(movePower,1250,TimeUnit.MILLISECONDS);
             wait(1000);
             robotController.slideBottomRight(movePower,1250,TimeUnit.MILLISECONDS);
             wait(1000);
*/

/*
             robotController.slideLeft(movePower,1500,TimeUnit.MILLISECONDS);
             wait(1000);
             robotController.slideRight(movePower,1500,TimeUnit.MILLISECONDS);
             wait(1000);
*/

/*
             robotController.slideLeft(movePower,12);
             wait(1000);
             robotController.slideRight(movePower,12);
             wait(1000);
*/


/*
             robotController.turnLeft(movePower,1500,TimeUnit.MILLISECONDS);
             wait(1000);
             robotController.turnRight(movePower,1500,TimeUnit.MILLISECONDS);
             wait(1000);
*/

/*
            robotController.turnLeft(0.05,90);
            wait(1000);
            robotController.turnRight(0.05,90);
*/
//            robotController.leftCalibrationFactor = 1.0;
            /*robotController.slideRight(movePower,18);
            wait(1000);
            robotController.slideLeft(movePower,18);
*/

/*
             robotController.splitStickArcadeDrive(0.1,0,0); // forward
             wait(500);
             robotController.stop();
             wait(1000);

             robotController.splitStickArcadeDrive(-0.1,0,0); // backward
             wait(500);
             robotController.stop();
             wait(1000);

             robotController.splitStickArcadeDrive(0,0.1,0); // slide right
             wait(1000);
             robotController.stop();
             wait(1000);

             robotController.splitStickArcadeDrive(0,-0.1,0); // slide left
             wait(1000);
             robotController.stop();
             wait(1000);

             robotController.splitStickArcadeDrive(0,0,0.1); // turn right
             wait(1000);
             robotController.stop();
             wait(1000);

             robotController.splitStickArcadeDrive(0,0,-0.1); // turn left
             wait(1000);
*/

//             robotController.gotoTarget(10, 45, 0.1, 0.1);
//
//             robotController.goToTarget(10, 40, 0, 0.25, 0.1);

//             robotController.goToTarget(-24, 5, -90, 0.5, 0.08);

             robotController.goToTarget(10, 40, 0.3);

//             robotController.slideAndGo(10, 40, 0.15);

//             robotController.goAndSlide(10, 40, 0.15);
//             robotController.goToY(40,0.25);
//             robotController.goToX(10,0.75);

             task1Complete = true;
             //telemetry.addData("task1Complete", task1Complete);
         }else{
             stop();
         }
         double[] robotPose = robotController.getRobotPose();
         telemetry.addData("RobotX: ", robotPose[0]);
         telemetry.addData("RobotY: ", robotPose[1]);
         telemetry.addData("RobotTheta: ", Math.toDegrees(robotPose[2]));
     }
 }
