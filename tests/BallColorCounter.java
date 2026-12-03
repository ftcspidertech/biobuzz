package org.firstinspires.ftc.teamcode.biobuzz.tests;

import android.graphics.Color;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Ball Color Counter", group = "Sensors")
public class BallColorCounter extends LinearOpMode {

    private NormalizedColorSensor colorSensor;
    private DistanceSensor distanceSensor;

    // Array to hold [Hue, Saturation, Value]
    private final float[] hsvValues = new float[3];

    // Counters for each ball color
    private int yellowCount = 0;
    private int blueCount = 0;
    private int redCount = 0;

    // State flag to prevent double-counting the same ball
    private boolean ballPresent = false;

    // Tune this threshold (in cm) based on your intake/chute width
    private static final double DETECTION_DISTANCE_CM = 7.0;

    @Override
    public void runOpMode() {
        // Must match the name in your Driver Hub configuration
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "entrySensor");
        distanceSensor = (DistanceSensor) colorSensor;
        if(colorSensor instanceof SwitchableLight){
            SwitchableLight light = (SwitchableLight) colorSensor;
            light.enableLight(true);
            telemetry.addLine("LED is ON");
        }
        // Increase gain if balls pass quickly or lighting is dim
        colorSensor.setGain(15.0f);

        telemetry.addLine("Initialized. Press Play to start counting.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 1. Read distance and normalized colors
            double distanceCm = distanceSensor.getDistance(DistanceUnit.CM);
            NormalizedRGBA colors = colorSensor.getNormalizedColors();
            telemetry.addData("RGBA","R:%.4f G:%.4f B:%.4f A:%.4f",
                    colors.red, colors.green, colors.blue, colors.alpha);

            // Find the brightest channel to scale everything up proportionally (0 tp 255)
            float maxChannel = Math.max(colors.red, Math.max(colors.green, colors.blue));
            int r=0, g=0, b=0;
            if (maxChannel>0.00005f){// Ignore noise
                r = (int)((colors.red/maxChannel)*255.0f);
                g = (int)((colors.green/maxChannel)*255.0f);
                b = (int)((colors.blue/maxChannel)*255.0f);
            }
            telemetry.addData("Scaled RGB","R:%d G:%d B:%d",
                    r, g, b);

            // 2. Convert NormalizedRGBA to HSV
            //Color.colorToHSV(colors.toColor(), hsvValues);
            Color.RGBToHSV(r, g, b, hsvValues);
            float hue = hsvValues[0];        // 0 to 360
            float saturation = hsvValues[1]; // 0.0 to 1.0
            float value = hsvValues[2];      // 0.0 to 1.0

            String currentBallColor = "NONE";

            // 3. Check if a ball is close enough to the sensor
            if (distanceCm <= DETECTION_DISTANCE_CM && saturation > 0.35f) {
                currentBallColor = classifyColor(hue);

                // Only count if this is a newly arrived ball (rising edge)
                if (!ballPresent && !currentBallColor.equals("UNKNOWN")) {
                    ballPresent = true;

                    switch (currentBallColor) {
                        case "YELLOW":
                            yellowCount++;
                            break;
                        case "BLUE":
                            blueCount++;
                            break;
                        case "RED":
                            redCount++;
                            break;
                    }
                }
            } else {
                // Reset flag once the ball leaves the sensor's view
                ballPresent = false;
            }

            // Optional: Press 'A' on gamepad1 to reset all counters
            if (gamepad1.a) {
                yellowCount = 0;
                blueCount = 0;
                redCount = 0;
            }

            // 4. Display live telemetry for tuning and match tracking
            telemetry.addData("Ball Detected", currentBallColor);
            telemetry.addData("Distance (cm)", "%.2f", distanceCm);
            telemetry.addData("HSV", "H: %.1f | S: %.2f | V: %.2f", hue, saturation, value);
            telemetry.addLine("-------------------------");
            telemetry.addData("Yellow Balls", yellowCount);
            telemetry.addData("Blue Balls", blueCount);
            telemetry.addData("Red Balls", redCount);
            telemetry.addData("Total Balls", (yellowCount + blueCount + redCount));
            telemetry.update();
        }
    }

    /**
     * Classifies Hue (0-360) into RED, YELLOW, or BLUE.
     * Adjust ranges using live telemetry values under your field lighting.
     */
    private String classifyColor(float hue) {
        if ((hue >= 0 && hue <= 22) || (hue >= 335 && hue <= 360)) {
            return "RED";
        } else if (hue >= 35 && hue <= 75) {
            return "YELLOW";
        } else if (hue >= 190 && hue <= 255) {
            return "BLUE";
        }
        return "UNKNOWN";
    }
}

