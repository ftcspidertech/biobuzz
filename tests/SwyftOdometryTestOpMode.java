package org.firstinspires.ftc.teamcode.biobuzz.tests;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.teamcode.biobuzz.navigation.SwyftTwoWheelOdometry;

@TeleOp(name = "SWYFT Two-Wheel Odometry Test")
public class SwyftOdometryTestOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Initialize IMU (adjust orientation to match your Control Hub mounting)
        IMU imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParams = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(imuParams);

        // Replace motor names with the ports your SWYFT pods are plugged into
        // Replace offsets (e.g., 5.25 and -4.5) with your measured physical distances in inches
        SwyftTwoWheelOdometry odometry = new SwyftTwoWheelOdometry(
                hardwareMap,
                "forwardEncoder",   // Port sharing forward odometry encoder
                "strafeEncoder",  // Port sharing strafe odometry encoder
                "imu",
                -8,          // Forward pod Y-offset (inches)
                -8          // Strafe pod X-offset (inches)
        );

        // Flip directions if pushing robot forward/left gives negative readings
        odometry.setEncoderDirections(false, false);

        waitForStart();
        imu.resetYaw();
        odometry.setPose(0, 0, 0);

        while (opModeIsActive()) {
            odometry.update();

            telemetry.addData("X (in)", "%.2f", odometry.getX());
            telemetry.addData("Y (in)", "%.2f", odometry.getY());
            telemetry.addData("Heading (deg)", "%.2f", odometry.getHeadingDegrees());
            telemetry.update();
        }
    }
}
