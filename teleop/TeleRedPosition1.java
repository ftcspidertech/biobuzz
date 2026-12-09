package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.biobuzz.controllers.IntakeController;
import org.firstinspires.ftc.teamcode.biobuzz.controllers.PollenFlyWheelController;
import org.firstinspires.ftc.teamcode.biobuzz.controllers.SpinDexerController;
import org.firstinspires.ftc.teamcode.biobuzz.navigation.TeleMecanumRobotController;

@TeleOp(name = "Tele Red Position 1")
public class TeleRedPosition1 extends OpMode{
     private TeleMecanumRobotController teleRobotController = null;
    private IntakeController intakeController = null;
    private SpinDexerController spinDexerController = null;
    private PollenFlyWheelController pollenFlyWheelController = null;

    @Override
    public void init() {
        teleRobotController = new TeleMecanumRobotController(hardwareMap,gamepad1,telemetry);

        spinDexerController = new SpinDexerController(hardwareMap, gamepad1, telemetry);
        //spinDexerController.setIsVariablePower(true);

        intakeController = new IntakeController(hardwareMap, gamepad1, telemetry, spinDexerController);
        //intakeController.setIsVariableSpeed(true);
        intakeController.collectionMode = true;

        pollenFlyWheelController = new PollenFlyWheelController(hardwareMap, gamepad1, intakeController,
                telemetry);
     }
 
     @Override
     public void loop() {
         teleRobotController.run();
         spinDexerController.run();
         intakeController.run();
         pollenFlyWheelController.run();

         telemetry.update();
     }
     
     @Override
     public void stop() {
         teleRobotController.stop();
         pollenFlyWheelController.stop();
         intakeController.stop();
         spinDexerController.stop();
     }
 }
