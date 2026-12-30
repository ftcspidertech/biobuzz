package org.firstinspires.ftc.teamcode.biobuzz.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.controllers.FlyWheelController;
import org.firstinspires.ftc.teamcode.biobuzz.controllers.IntakeControllerWithRamp;
import org.firstinspires.ftc.teamcode.biobuzz.navigation.TeleMecanumRobotController;

@TeleOp(name = "Fly Wheel Test")
public class TestFlyWheelController extends OpMode {

    private FlyWheelController flyWheelController = null;
    private IntakeControllerWithRamp intakeController = null;
    private TeleMecanumRobotController teleRobotController = null;

    @Override
    public void init() {
        intakeController = new IntakeControllerWithRamp(hardwareMap, gamepad1, telemetry);
//        intakeController.collectionMode = false;
        intakeController.setIsVariableSpeed(true);
        flyWheelController = new FlyWheelController(hardwareMap, gamepad1, intakeController, telemetry);
        flyWheelController.setIsVariableSpeed(true);
        teleRobotController = new TeleMecanumRobotController(hardwareMap, gamepad1, telemetry);
    }

    @Override
    public void loop() {
        intakeController.run();
        flyWheelController.run();
        teleRobotController.run();
    }

    @Override
    public void stop(){
        teleRobotController.stop();
        flyWheelController.stop();
        intakeController.stop();
    }
}
