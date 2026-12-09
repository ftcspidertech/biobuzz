package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.controllers.IntakeController;
import org.firstinspires.ftc.teamcode.biobuzz.controllers.PollenFlyWheelController;
import org.firstinspires.ftc.teamcode.biobuzz.controllers.SpinDexerController;
import org.firstinspires.ftc.teamcode.biobuzz.navigation.DrivetrainKinematics;
import org.firstinspires.ftc.teamcode.biobuzz.navigation.MecanumRobotController;

@Autonomous(name = "Auto Red Position 1")
//@TeleOp(name = "BioBuzz Tele Robot")
public class AutoRedPosition1 extends OpMode{
    private MecanumRobotController robotController = null;
    private ElapsedTime autoLauncherTimer = new ElapsedTime();
    private double movePower = 0.075;
    private boolean task1Complete = false;

    //     DcMotor intakeMotor = null;
    private DrivetrainKinematics kinematics = null;
    private Pose2d robotPose = null;
    private IntakeController intakeController = null;
    private SpinDexerController spinDexerController = null;
    private PollenFlyWheelController pollenFlyWheelController = null;

    @Override
    public void init() {
        initControllers();
    }

    private void initControllers(){
        robotController = new MecanumRobotController(hardwareMap,telemetry);
        //robotController.tickTolerance = 0;
        spinDexerController = new SpinDexerController(hardwareMap, gamepad1, telemetry);
        intakeController = new IntakeController(hardwareMap, gamepad1, telemetry, spinDexerController);
        //intakeController.collectionMode = true;
        pollenFlyWheelController = new PollenFlyWheelController(hardwareMap, gamepad1,
                intakeController, telemetry);
    }
    @Override
    public void loop() {
        //telemetry.addLine("Running task loop");
        if(task1Complete){ // Return if all tasks are complete.
            stop();
            //telemetry.addLine("All tasks complete.");
            return;
        }
        pollenFlyWheelController.run();
        spinDexerController.run();
        intakeController.run();
        taskLoop();
        telemetry.update();
    }

    @Override
    public void stop() {
        robotController.stop();
        pollenFlyWheelController.stop();
        intakeController.stop();
        spinDexerController.stop();
    }

    private void waitms(long ms){
        try{
            Thread.sleep(ms);
        } catch (Exception e) {
            telemetry.addLine(e.getMessage());
        }
    }

    private void taskLoop(){
        //telemetry.addLine("Inside task loop:");

        if(!task1Complete) {
            // Speed up fly wheel.
            waitms(500);
            pollenFlyWheelController.startKickerWheel();
            waitms(3000);
            pollenFlyWheelController.stopKickerWheel();
            intakeController.collectionMode = true;
            intakeController.setSpeed(700);
            // 26,26, 18 & 77
            robotController.goToX(26,0.25); //go forward
            robotController.goToY(33,0.25);//left
            robotController.goToTarget(77,18,0.25);//slide towards parking zone

            task1Complete = true;
            //telemetry.addLine("--> task1 complete");
            stop();
        }

//        double[] robotPose = robotController.getRobotPose();
//        telemetry.addData("RobotX: ", robotPose[0]);
//        telemetry.addData("RobotY: ", robotPose[1]);
//        telemetry.addData("RobotTheta: ", Math.toDegrees(robotPose[2]));
    }
}
